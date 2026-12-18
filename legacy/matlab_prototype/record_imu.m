function csvPath = record_imu(port, duration_s, outputDir)
% RECORD_IMU Record imu_nrf24_rx_stream CSV at 230400 baud.
% Example: csvPath = record_imu("COM5", 60);
% Base MATLAB serialport (R2019b+). No Arduino support package required.
% Raw serial bytes and validated CSV are saved separately. No live plotting.
% PC timestamps describe chunk reads, NOT sensor measurement times.
% Ctrl+C closes files/port; already written data remains on disk.
if nargin < 2, duration_s = 60; end
if nargin < 3, outputDir = fullfile(pwd, 'imu_records'); end
validateattributes(duration_s, {'numeric'}, {'scalar','real','finite','positive'});
if ~isfolder(outputDir), mkdir(outputDir); end
[~, uniqueName] = fileparts(tempname(outputDir));
stem = ['imu_' datestr(now, 'yyyymmdd_HHMMSS') '_' uniqueName];
csvPath = fullfile(outputDir, [stem '.csv']);
rawPath = fullfile(outputDir, [stem '_serial.txt']);
fid = fopen(csvPath, 'w');
if fid < 0, error('Cannot create CSV.'); end
fileCleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
raw = fopen(rawPath, 'wb');
if raw < 0, error('Cannot create raw log.'); end
rawCleanup = onCleanup(@() fclose(raw)); %#ok<NASGU>
fprintf(fid, ['pc_read_s,seq,sample_us,rx_us,ax_raw,ay_raw,az_raw,' ...
    'gx_raw,gy_raw,gz_raw,temp_raw,rx_queue_drops\n']);

s = serialport(port, 230400, 'Timeout', 1);
portCleanup = onCleanup(@() delete(s)); %#ok<NASGU>
% Do not flush: preserve startup messages and all bytes received here.
clockStart = tic;
pending = uint8([]);
rows = 0; invalid = 0; missing = 0; duplicates = 0; discontinuities = 0;
previousSeq = []; firstRead = NaN; lastRead = NaN; lastReport = 0;
maxQueueDrops = 0;
fprintf('Recording %s. Keep sensor still for the first 5 seconds.\n', port);
fprintf('CSV: %s\n', csvPath);
fprintf('Duration starts at first valid sample. Ctrl+C stops early.\n');

while true
    elapsed = toc(clockStart);
    if isnan(firstRead)
        if elapsed > 10
            warning('No valid sample within 10 s. Check port/baud/TX; inspect raw log.');
            break;
        end
    elseif elapsed - firstRead >= duration_s
        break;
    end
    available = s.NumBytesAvailable;
    if available == 0
        pause(0.001);
        continue;
    end
    bytes = read(s, available, 'uint8');
    hostTime = toc(clockStart);
    fwrite(raw, bytes, 'uint8'); % Preserve even malformed/partial lines.
    pending = [pending reshape(uint8(bytes), 1, [])]; %#ok<AGROW>
    endings = find(pending == 10); % Accept both LF and CRLF firmware.
    beginAt = 1;
    for k = 1:numel(endings)
        txt = strtrim(char(pending(beginAt:endings(k)-1)));
        beginAt = endings(k) + 1;
        if isempty(txt), continue; end
        if txt(1) == '#'
            fprintf('%s\n', txt);
            continue;
        end
        fields = strsplit(txt, ',', 'CollapseDelimiters', false);
        good = numel(fields) == 11;
        if good
            good = all(cellfun(@(x) ~isempty(regexp(x, '^-?\d+$', 'once')), fields));
        end
        if good
            v = str2double(fields);
            good = all(isfinite(v)) && all(v([1:3 11]) >= 0) && ...
                all(v([1:3 11]) <= 4294967295) && ...
                all(v(4:10) >= -32768) && all(v(4:10) <= 32767);
        end
        if ~good
            invalid = invalid + 1;
            continue;
        end
        fprintf(fid, '%.6f,%s\n', hostTime, txt);
        rows = rows + 1;
        if isnan(firstRead), firstRead = hostTime; end
        lastRead = hostTime;
        maxQueueDrops = max(maxQueueDrops, v(11));
        if ~isempty(previousSeq)
            step = mod(v(1) - previousSeq, 4294967296);
            if step == 0
                duplicates = duplicates + 1;
            elseif step < 2147483648
                missing = missing + step - 1;
            else
                discontinuities = discontinuities + 1;
            end
        end
        previousSeq = v(1);
    end
    pending = pending(beginAt:end);
    if numel(pending) > 4096
        % Corrupt stream without newline; raw bytes are still preserved.
        pending = uint8([]);
        invalid = invalid + 1;
    end
    if hostTime - lastReport >= 1
        fprintf('Samples=%d | sequence gaps=%d | queue counter max=%d\n', ...
            rows, missing, maxQueueDrops);
        lastReport = hostTime;
    end
end

rate = NaN;
if rows > 1 && lastRead > firstRead
    rate = (rows - 1) / (lastRead - firstRead);
end
fprintf('\nSaved %d samples; host-observed mean %.2f samples/s.\n', rows, rate);
fprintf('Missing seq=%d, duplicates=%d, reset/backward events=%d.\n', ...
    missing, duplicates, discontinuities);
fprintf('Invalid lines=%d; max reported queue drops=%d.\n', invalid, maxQueueDrops);
fprintf('Trailing partial bytes=%d (preserved in raw log).\n', numel(pending));
fprintf('Raw log: %s\n', rawPath);
fprintf(['Sequence gaps cover this capture only; they do not identify the loss source.\n' ...
    'Queue counter may include losses before this capture.\n' ...
    'sample_us/rx_us wrap separately; unwrap and segment resets before analysis.\n']);
end
