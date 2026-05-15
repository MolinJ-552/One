clear; close all; clc;

% -------------------- 1. Select file --------------------
[file, path] = uigetfile('*.bin', '选择数据文件', 'matlab3.bin');
if isequal(file, 0)
    return;
end
filePath = fullfile(path, file);

% -------------------- 2. Parse config from current firmware --------------------
SECTOR_SIZE = 512;

% From MDK/source/main.c
FRAME_BYTES = 32256;
FRAME_WORDS = FRAME_BYTES / 2;
ADC_DATA_WORDS = 16124;

% From MDK/source/adc.c
NUM_CHANNELS = 3;                 % ADC_MX_CH11 | ADC_MX_CH12 | ADC_MX_CH13
ADC_BITS = 12;
VREF = 3.0;

% Frame tail layout written by Stamp_FrameTail():
% [frame_low16, frame_high16, 0x0000, 0x0D0A]
TAIL1 = hex2dec('0000');
TAIL2 = hex2dec('0D0A');

% DMA moves 3 words per trigger. Current firmware sets ADC_DMA_FRAME_WORDS=16124,
% so the last 2 uint16 words in the ADC area are not part of a complete 3-channel sample.
VALID_ADC_WORDS = floor(ADC_DATA_WORDS / NUM_CHANNELS) * NUM_CHANNELS;
SAMPLES_PER_CH_PER_FRAME = VALID_ADC_WORDS / NUM_CHANNELS;
UNUSED_ADC_WORDS_PER_FRAME = ADC_DATA_WORDS - VALID_ADC_WORDS;

channelLabels = {'CH11', 'CH12', 'CH13'};
fftChannel = 1;                   % 1->CH11, 2->CH12, 3->CH13
zoomCenter = 100000;
zoomHalfWidth = 2000;

% -------------------- 3. Sampling rate from current timer config --------------------
% From MDK/source/main.c + tim.c:
% SystemCoreClock = 200 MHz
% PCLK3 = HCLK / 4
% TMR4 clock divider = 2
% TMR4 period = 70
SYSTEM_CORE_CLOCK = 200e6;
PCLK3_DIV = 4;
TMR4_CLK_DIV = 2;
TMR4_PERIOD = 70;
Fs = SYSTEM_CORE_CLOCK / PCLK3_DIV / TMR4_CLK_DIV / TMR4_PERIOD;

% -------------------- 4. Read file --------------------
fid = fopen(filePath, 'rb');
if fid == -1
    error('文件打开失败: %s', filePath);
end

fseek(fid, SECTOR_SIZE, 'bof');   % Block 0 is reserved; data starts from block 1
raw_uint16 = fread(fid, inf, 'uint16=>uint16');
fclose(fid);

if isempty(raw_uint16)
    error('文件中没有可解析的数据。');
end

% -------------------- 5. Fixed-length frame parsing --------------------
total_full_frames = floor(numel(raw_uint16) / FRAME_WORDS);
if total_full_frames == 0
    error('文件不足一个完整帧。');
end

raw_uint16 = raw_uint16(1 : total_full_frames * FRAME_WORDS);
frame_matrix = reshape(raw_uint16, FRAME_WORDS, total_full_frames);

tail_ok = frame_matrix(ADC_DATA_WORDS + 3, :) == TAIL1 & ...
          frame_matrix(ADC_DATA_WORDS + 4, :) == TAIL2;

valid_frame_matrix = frame_matrix(:, tail_ok);
valid_frame_count = size(valid_frame_matrix, 2);

if valid_frame_count == 0
    error('没有找到尾标记正确的有效帧，请检查 bin 文件是否来自当前固件格式。');
end

invalid_frame_count = total_full_frames - valid_frame_count;

% -------------------- 6. Extract frame counter --------------------
frame_low = uint32(valid_frame_matrix(ADC_DATA_WORDS + 1, :));
frame_high = uint32(valid_frame_matrix(ADC_DATA_WORDS + 2, :));
frame_counts = bitor(frame_low, bitshift(frame_high, 16));

% -------------------- 7. Extract ADC data --------------------
adc_words = valid_frame_matrix(1:VALID_ADC_WORDS, :);
adc_words = reshape(adc_words, NUM_CHANNELS, []);
adc_words = bitand(adc_words, uint16(2^ADC_BITS - 1));

unused_words = valid_frame_matrix(VALID_ADC_WORDS + 1 : ADC_DATA_WORDS, :);
unused_nonzero_count = nnz(unused_words);

actual_samples = size(adc_words, 2);
adc_voltage = double(adc_words) * VREF / (2^ADC_BITS - 1);

% -------------------- 8. Print summary --------------------
fprintf('解析完成: 有效帧 %d / 总完整帧 %d\n', valid_frame_count, total_full_frames);
fprintf('无效帧(尾标记错误): %d\n', invalid_frame_count);
fprintf('每帧每通道样本数: %d\n', SAMPLES_PER_CH_PER_FRAME);
fprintf('总样本数(每通道): %d\n', actual_samples);
fprintf('当前电压换算使用 VREF = %.2f V\n', VREF);
fprintf('根据当前工程配置计算 Fs = %.3f Hz\n', Fs);

if UNUSED_ADC_WORDS_PER_FRAME > 0
    fprintf(['注意: 当前固件每帧 ADC 数据区末尾有 %d 个 uint16 未组成完整 3 通道采样组，', ...
             'MATLAB 已自动忽略。\n'], UNUSED_ADC_WORDS_PER_FRAME);
    fprintf('这些未使用字的非零个数: %d\n', unused_nonzero_count);
end

if valid_frame_count > 1
    frame_diff = diff(double(frame_counts));
    fprintf('frame counter 增量范围: min = %.0f, max = %.0f\n', min(frame_diff), max(frame_diff));
end

% -------------------- 9. Plot frame counter --------------------
figure('Name', 'Frame Counter');
plot(double(frame_counts), 'LineWidth', 1.0);
title('Frame Counter');
xlabel('Valid Frame Index');
ylabel('Frame Counter');
grid on;

% -------------------- 10. Plot all channels --------------------
for ch = 1:NUM_CHANNELS
    figure('Name', ['ADC ' channelLabels{ch} ' Full']);
    plot(adc_voltage(ch, :), 'LineWidth', 1.0);
    axis([1, actual_samples, 0, VREF]);
    title(['ADC ' channelLabels{ch} ' Voltage']);
    xlabel('Sample');
    ylabel('Voltage (V)');
    grid on;
end

% -------------------- 11. Plot zoomed channels --------------------
zoomStart = max(1, zoomCenter - zoomHalfWidth);
zoomEnd = min(actual_samples, zoomCenter + zoomHalfWidth);

if zoomStart < zoomEnd
    for ch = 1:NUM_CHANNELS
        figure('Name', ['ADC ' channelLabels{ch} ' Zoom']);
        plot(adc_voltage(ch, :), 'LineWidth', 1.0);
        axis([zoomStart, zoomEnd, 0, VREF]);
        title(['ADC ' channelLabels{ch} ' Voltage (Zoom)']);
        xlabel('Sample');
        ylabel('Voltage (V)');
        grid on;
    end
end

% -------------------- 12. FFT --------------------
X = adc_voltage(fftChannel, :);
X = X - mean(X);

L = length(X);
if L > 1
    w = hann(L)';
    Xw = X .* w;

    Y = fft(Xw);
    P2 = abs(Y / L);
    P1 = P2(1:floor(L / 2) + 1);
    if numel(P1) > 2
        P1(2:end-1) = 2 * P1(2:end-1);
    end

    f = Fs * (0:floor(L / 2)) / L;

    figure('Name', ['FFT ' channelLabels{fftChannel}]);
    plot(f, P1, 'LineWidth', 1.0);
    xlabel('Frequency (Hz)');
    ylabel('|P1(f)|');
    title(['Single-Sided Amplitude Spectrum - ' channelLabels{fftChannel}]);
    grid on;
end
