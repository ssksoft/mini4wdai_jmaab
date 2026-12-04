function T = runFastest(runS)
%RUNFASTEST  最速制御（optimize_running.ino）で走らせ、終わったら IMU データを受け取る（MATLAB R2025b）
%
%   runFastest          10 秒走行
%   runFastest(20)      20 秒走行（最大 37 秒）
%   T = runFastest(...) 受け取ったデータを table で返す（CSV にも保存）
%
%   流れ：接続 → 走行開始を指示 → 車は 2 秒ブレーキで静止（ジャイロのゼロ点測定）→ runS 秒、最速制御で走行
%         → ショートブレーキで停止 → 0.5 秒後に記録終了 → 一気に転送 → CSV 保存とグラフ
%   車はスタート位置に置き、2 秒の静止中は触らないでください。Ctrl+C で止めると、車にも停止を送ります。
%
%   記録の中身（200 Hz）：時刻、ジャイロ・加速度（車体の軸：x 前、y 左、z 上）、デューティ、制御のモード、電池電圧
%     モード 1 静止(WAIT) 2 走行(RUN) 3 手前ブレーキ(EARLY) 4 登り口ブレーキ(BRAKE) 5 ブレーキ後(AFTER) 6 停止(STOP)
%
%   IMU の向きの確かめ方（最初の 1 回は必ず見てください。違えば .ino の BODY_FROM_SENSOR を直す）
%     ・静止中：az が約 +1 g（ax, ay は約 0）            → z が上
%     ・走り出した瞬間：ax がプラス                       → x が前
%     ・右回りのコースのカーブ：gz がマイナス             → z の回る向き
%     ・レーンチェンジの登り口：gy がマイナスに大きく振れる → 機首上げの向き（ここでモード 4 になるのが正常）

arguments
    runS (1,1) double {mustBePositive, mustBeLessThanOrEqual(runS, 37)} = 10
end

CMD_RUN_START    = 7;
CMD_RUN_STOP     = 8;
CMD_STREAM_START = 6;
CMD_LOG_GET      = 2;
WAIT_S           = 2.0;      % .ino の START_WAIT_S と同じ
TAIL_S           = 0.5;      % .ino の RUN_TAIL_MS と同じ
MAX_SAMPLES      = 8000;     % .ino の IMU_LOG_CAP と同じ

global MINI4AI_RX
MINI4AI_RX = struct('packets', {cell(1, MAX_SAMPLES)}, 'meta', [], 'done', false, 'received', 0);

% ---- 接続
fprintf("接続しています...\n");
try
    b = connectMini4ai();
catch err
    error("Mini4AI-IMU が見つかりません（%s）\n" + ...
          "  1) 前に作った接続が残っていないか：clear all を実行してから、もう一度\n" + ...
          "  2) blelist で Mini4AI-IMU が一覧に出るか\n" + ...
          "  3) 出なければ車の電源を入れ直す（LED が2秒に1回短く光れば走行指示待ち）", err.message);
end
chars = getMini4aiCharacteristics(b);

status = double(read(chars.status));
fprintf("状態 = %s\n", statusName(status));
if status == 0
    error("MG24 がエラー状態です。電源を入れ直してください。");
end
if status == 1     % 記録中（前回の走行が残っている）→ 止めてから始める
    write(chars.cmd, uint8(CMD_RUN_STOP), "uint8");
    pause(0.3);
end

% 受信の準備（購読は 1 回だけ。購読し直すと同じパケットが二重に届くことがある）
subscribe(chars.bulk);
chars.bulk.DataAvailableFcn = @mini4aiOnData;
cleaner = onCleanup(@() finish(chars));   % Ctrl+C や エラーでも、停止コマンドと後片付けをする

% ---- 走行開始
runMs = round(runS * 1000);
write(chars.cmd, uint8([CMD_RUN_START, mod(runMs, 256), floor(runMs / 256)]), "uint8");
pause(0.3);
MINI4AI_RX.meta = [];      % 指示より前に届いていた古いメタデータ（前回の走行分）は捨てる
fprintf("走行開始を指示しました：%.0f 秒静止（触らないでください）→ %.1f 秒、最速制御で走行\n", WAIT_S, runS);

% ---- 記録終了を待つ（終わると車がメタデータを自動で送ってくる）
t0 = tic;
limitS = WAIT_S + runS + TAIL_S + 10;
lastShown = -1;
while isempty(MINI4AI_RX.meta)
    pause(0.1);
    el = toc(t0);
    if floor(el) ~= lastShown
        lastShown = floor(el);
        if el < WAIT_S,                fprintf("  静止中（ゼロ点測定）%d s\n", lastShown);
        elseif el < WAIT_S + runS,     fprintf("  走行中 %d s\n", lastShown);
        end
    end
    if el > limitS
        error("記録終了の知らせが届きません（%.0f 秒待ちました）。接続が切れた可能性があります。車を PC に近づけてから、もう一度実行してください。", limitS);
    end
end
meta = MINI4AI_RX.meta;
fprintf("停止しました。サンプル %d 個（%d Hz）\n", meta.imuCount, meta.sampleHz);
if meta.protocolVersion < 3
    error("車のファームウェアが optimize_running.ino ではありません（プロトコル %d）。", meta.protocolVersion);
end
if meta.imuCount == 0
    error("データがありません。");
end

% ---- 一気に転送
fprintf("転送しています...\n");
t1 = tic;
write(chars.cmd, uint8(CMD_STREAM_START), "uint8");
lastCount = -1; stillSince = tic;
while ~MINI4AI_RX.done
    pause(0.1);
    if MINI4AI_RX.received ~= lastCount
        lastCount = MINI4AI_RX.received; stillSince = tic;
    elseif toc(stillSince) > 3          % 3 秒届かなければ、届いた分で打ち切って再要求に回す
        break;
    end
end

% ---- 取りこぼしを 1 サンプルずつ再要求（最大 3 巡）
for pass = 1:3
    missing = find(cellfun(@isempty, MINI4AI_RX.packets(1:meta.imuCount))) - 1;
    if isempty(missing), break; end
    fprintf("  取りこぼし %d 個を再要求（%d 回目）\n", numel(missing), pass);
    for seq = missing
        write(chars.cmd, uint8([CMD_LOG_GET, mod(seq, 256), floor(seq / 256)]), "uint8");
    end
    pause(1.0);
end
missing = find(cellfun(@isempty, MINI4AI_RX.packets(1:meta.imuCount)));
fprintf("転送完了 %.1f 秒（受信 %d / %d）\n", toc(t1), meta.imuCount - numel(missing), meta.imuCount);
if ~isempty(missing)
    warning("%d 個のサンプルを受け取れませんでした（NaN にしています）。", numel(missing));
end

% ---- 保存とグラフ
data = nan(meta.imuCount, 10);
for k = 1:meta.imuCount
    p = MINI4AI_RX.packets{k};
    if ~isempty(p), data(k, :) = parseSamplePacket(p); end
end
T = table(data(:,1), data(:,2), data(:,3), data(:,4), data(:,5), data(:,6), data(:,7), data(:,8), data(:,9), data(:,10), ...
    'VariableNames', {'time_s','gx_dps','gy_dps','gz_dps','ax_g','ay_g','az_g','duty','mode','vbat_V'});
T.Properties.UserData = struct('run_s', runS);
filename = "Mini4AI_fastest_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + sprintf("_run%.0fs.csv", runS);
writetable(T, filename);
fprintf("保存しました: %s\n", filename);
if max(T.time_s) < WAIT_S + runS - 0.2
    fprintf("予定より早く止まりました（%.1f 秒。転覆して止まった、または停止コマンド）。\n", max(T.time_s));
end
fprintf("実際の記録間隔 %.1f ms（%.0f Hz）\n", 1000 * median(diff(T.time_s), 'omitnan'), 1 / median(diff(T.time_s), 'omitnan'));
nBrake = sum(diff([0; T.mode == 4]) == 1);
nEarly = sum(diff([0; T.mode == 3]) == 1);
fprintf("登り口ブレーキ %d 回、手前ブレーキ %d 回\n", nBrake, nEarly);
plotImuTable(T, WAIT_S, runS);
end

%% ============================================================
%  BLE
%  ============================================================
function chars = getMini4aiCharacteristics(b)
    SERVICE_UUID = "12345678-1234-5678-1234-56789abcdef0";
    chars.cmd    = characteristic(b, SERVICE_UUID, "12345678-1234-5678-1234-56789abcdef4");
    chars.status = characteristic(b, SERVICE_UUID, "12345678-1234-5678-1234-56789abcdef5");
    chars.bulk   = characteristic(b, SERVICE_UUID, "12345678-1234-5678-1234-56789abcdefc");
end

% 名前で接続し、だめなら一覧からアドレスを探して接続（電波が弱いと名前での接続に失敗しやすい）
function b = connectMini4ai()
    for attempt = 1:3
        try
            b = ble("Mini4AI-IMU");
            return;
        catch
            L = blelist("Timeout", 5);
            hit = L(L.Name == "Mini4AI-IMU", :);
            if ~isempty(hit)
                fprintf("  名前では接続できなかったので、アドレス %s で接続します（電波の強さ %d dBm）\n", ...
                    hit.Address(1), hit.RSSI(1));
                if hit.RSSI(1) < -85
                    fprintf("  電波が弱いです。車を PC（Bluetooth アダプター）に近づけてください。\n");
                end
                try
                    b = ble(hit.Address(1));
                    return;
                catch
                end
            end
        end
        pause(1);
    end
    error("3 回試しましたが接続できませんでした。");
end

function s = statusName(v)
    names = ["ERROR", "記録中", "転送準備完了", "転送中", "走行指示待ち"];
    if v >= 0 && v < numel(names), s = names(v + 1); else, s = "不明(" + v + ")"; end
end

% 通知 1 件ごとに呼ばれる。'oldest' で 1 件ずつ取り出す（'latest' だと溜まった分が捨てられる）
function mini4aiOnData(src, ~)
    global MINI4AI_RX
    p = uint8(read(src, 'oldest'));
    if numel(p) < 3, return; end
    marker = leU16(p, 1);
    if marker == hex2dec('FFFE') && numel(p) >= 16          % メタデータ
        MINI4AI_RX.meta = struct('imuCount', double(leU16(p, 4)), 'overflowCount', double(leU16(p, 6)), ...
                                 'protocolVersion', double(p(10)), 'sampleHz', double(leU32(p, 13)));
    elseif marker == hex2dec('FFFF')                        % 転送の終わり
        MINI4AI_RX.done = true;
    elseif (numel(p) == 19 && p(3) == 2) || (numel(p) == 20 && p(3) == 3)                      % サンプル
        idx = double(marker) + 1;
        if idx <= numel(MINI4AI_RX.packets)
            if isempty(MINI4AI_RX.packets{idx}), MINI4AI_RX.received = MINI4AI_RX.received + 1; end
            MINI4AI_RX.packets{idx} = p;
        end
    end
end

% 終了時（正常・Ctrl+C・エラーのどれでも）：車を止めて、受信を片付ける
function finish(chars)
    try, write(chars.cmd, uint8(8), "uint8"); catch, end    % CMD_RUN_STOP（止まっていれば何もしない）
    try, chars.bulk.DataAvailableFcn = []; catch, end
    try, unsubscribe(chars.bulk); catch, end
end

%% ============================================================
%  Packet / output
%  ============================================================
% サンプル（type 2 は 19 byte、type 3 は 20 byte）：[seq u16][type][tMs u16][gx gy gz ax ay az : i16][duty u8][mode u8][vbat u8]
%   vbat（電池電圧、20 mV 単位）は type 3 だけ。type 2 では NaN
%   ジャイロ dps x 10、加速度 g x 1000、デューティ 0..255
function row = parseSamplePacket(p)
    timeS = double(leU16(p, 4)) / 1000;
    gyro  = double([leI16(p, 6),  leI16(p, 8),  leI16(p, 10)]) / 10;
    accel = double([leI16(p, 12), leI16(p, 14), leI16(p, 16)]) / 1000;
    vbat = NaN;
    if numel(p) >= 20, vbat = double(p(20)) * 0.02; end
    row = [timeS, gyro, accel, double(p(18)) / 255, double(p(19)), vbat];
end

function plotImuTable(T, waitS, runS)
    figure('Name', 'Mini4AI 最速制御');
    marks = [waitS, waitS + runS];
    ax1 = subplot(3,1,1); plot(T.time_s, [T.gx_dps T.gy_dps T.gz_dps]); grid on;
    xline(marks, '--', {'走行開始', '停止'});
    ylabel("Gyro [dps]"); legend("gx", "gy（登り口でマイナス）", "gz（右カーブでマイナス）");
    ax2 = subplot(3,1,2); plot(T.time_s, [T.ax_g T.ay_g T.az_g]); grid on; xline(marks, '--');
    ylabel("Accel [g]"); legend("ax", "ay", "az");
    ax3 = subplot(3,1,3);
    yyaxis left;  plot(T.time_s, T.duty, 'LineWidth', 1); ylabel("Duty"); ylim([-0.05 1.05]);
    yyaxis right; stairs(T.time_s, T.mode); ylabel("Mode"); ylim([0.5 6.5]);
    yticks(1:6); yticklabels(["静止", "走行", "手前ブレーキ", "登り口ブレーキ", "ブレーキ後", "停止"]);
    grid on; xlabel("Time [s]");
    linkaxes([ax1 ax2 ax3], 'x');
end

%% ============================================================
%  Little-endian helpers
%  ============================================================
function v = leU16(p, i)
    v = double(p(i)) + 256 * double(p(i+1));
end
function v = leU32(p, i)
    v = uint32(p(i)) + bitshift(uint32(p(i+1)), 8) + bitshift(uint32(p(i+2)), 16) + bitshift(uint32(p(i+3)), 24);
end
function v = leI16(p, i)
    v = typecast(uint16(p(i)) + bitshift(uint16(p(i+1)), 8), 'int16');
end
