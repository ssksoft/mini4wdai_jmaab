function T = runMini4AI(runS, dutyPct, startDelayS)
%RUNMINI4AI  MATLAB から走行を指示し、一定時間で止めて IMU データを受け取る（MATLAB R2025b）
%
%   runMini4AI              5 秒、デューティ 50% で走行
%   runMini4AI(3)           3 秒走行
%   runMini4AI(3, 70)       3 秒、デューティ 70%
%   runMini4AI(3, 70, 2)    走り出す前に 2 秒静止（IMU のゼロ点確認用。既定 1 秒）
%   T = runMini4AI(...)     受け取ったデータを table で返す（CSV にも保存）
%
%   流れ：接続 → 走行開始を指示 → 車は (startDelayS) 秒静止してから runS 秒走り、自動で停止
%         → 0.5 秒後に記録終了 → 一気に転送（取りこぼしは 1 サンプルずつ再要求）→ CSV 保存とグラフ
%
%   途中で Ctrl+C を押すと、車に停止コマンドを送ってから終わります。
%   必要なファームウェア：get_imu_with_run.ino（CMD_RUN_START = 7 に対応したもの）

arguments
    runS        (1,1) double {mustBePositive, mustBeLessThanOrEqual(runS, 38)} = 5
    dutyPct     (1,1) double {mustBeInRange(dutyPct, 0, 100)} = 50
    startDelayS (1,1) double {mustBeNonnegative, mustBeLessThanOrEqual(startDelayS, 10)} = 1
end

CMD_RUN_START    = 7;
CMD_RUN_STOP     = 8;
CMD_STREAM_START = 6;
CMD_LOG_GET      = 2;
TAIL_S           = 0.5;      % ファームウェアの RUN_TAIL_MS と同じ
MAX_SAMPLES      = 8000;     % ファームウェアの IMU_LOG_CAP と同じ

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
runMs   = round(runS * 1000);
delayMs = round(startDelayS * 1000);
duty    = uint8(round(dutyPct / 100 * 255));
cmd = uint8([CMD_RUN_START, mod(runMs, 256), floor(runMs / 256), duty, mod(delayMs, 256), floor(delayMs / 256)]);
write(chars.cmd, cmd, "uint8");
pause(0.3);
MINI4AI_RX.meta = [];      % 指示より前に届いていた古いメタデータ（前回の走行分）は捨てる
fprintf("走行開始を指示しました：%.1f 秒静止 → %.1f 秒走行（デューティ %d%%）\n", startDelayS, runS, round(dutyPct));

% ---- 記録終了を待つ（終わると車がメタデータを自動で送ってくる）
t0 = tic;
limitS = startDelayS + runS + TAIL_S + 10;
lastShown = -1;
while isempty(MINI4AI_RX.meta)
    pause(0.1);
    el = toc(t0);
    if floor(el) ~= lastShown
        lastShown = floor(el);
        if el < startDelayS,                fprintf("  静止中 %d s\n", lastShown);
        elseif el < startDelayS + runS,     fprintf("  走行中 %d s\n", lastShown);
        end
    end
    if el > limitS
        error("記録終了の知らせが届きません（%.0f 秒待ちました）。接続が切れた可能性があります。downloadMini4AI で取り出せます。", limitS);
    end
end
meta = MINI4AI_RX.meta;
fprintf("停止しました。サンプル %d 個（%d Hz）\n", meta.imuCount, meta.sampleHz);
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
data = nan(meta.imuCount, 7);
for k = 1:meta.imuCount
    p = MINI4AI_RX.packets{k};
    if ~isempty(p), data(k, :) = parseSamplePacket(p); end
end
T = table(data(:,1)/1e6, data(:,2), data(:,3), data(:,4), data(:,5), data(:,6), data(:,7), ...
    'VariableNames', {'time_s','gx_dps','gy_dps','gz_dps','ax_g','ay_g','az_g'});
T.Properties.UserData = struct('run_s', runS, 'duty_pct', dutyPct, 'start_delay_s', startDelayS);
filename = "Mini4AI_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ...
    sprintf("_run%.1fs_duty%d.csv", runS, round(dutyPct));
writetable(T, filename);
fprintf("保存しました: %s\n", filename);
plotImuTable(T, startDelayS, runS);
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
    elseif numel(p) == 19 && p(3) == 1                      % サンプル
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
% サンプル（19 byte）：ジャイロ dps x 10、加速度 g x 1000
function row = parseSamplePacket(p)
    timeUs = double(leU32(p, 4));
    gyro   = double([leI16(p, 8),  leI16(p, 10), leI16(p, 12)]) / 10;
    accel  = double([leI16(p, 14), leI16(p, 16), leI16(p, 18)]) / 1000;
    row = [timeUs, gyro, accel];
end

function plotImuTable(T, startDelayS, runS)
    figure;
    subplot(2,1,1); plot(T.time_s, [T.gx_dps T.gy_dps T.gz_dps]); grid on;
    xline([startDelayS, startDelayS + runS], '--', {'走行開始', '停止'});
    xlabel("Time [s]"); ylabel("Gyro [dps]"); legend("gx", "gy", "gz");
    subplot(2,1,2); plot(T.time_s, [T.ax_g T.ay_g T.az_g]); grid on;
    xline([startDelayS, startDelayS + runS], '--');
    xlabel("Time [s]"); ylabel("Accel [g]"); legend("ax", "ay", "az");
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
