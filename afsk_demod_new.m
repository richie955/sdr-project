function bitstream = afsk_demod_new(audio, fs)

% Ensure row vector
audio = audio(:).';
audio = audio / (max(abs(audio)) + 1e-6);

Rb = 1200;
Ns = round(fs / Rb);

f_mark  = 1200;
f_space = 2200;

%% 1. VECTORIZED QUADRATURE DEMODULATION
% Create continuous oscillators for the entire audio length at once
t = (0:length(audio)-1) / fs;
mark_osc  = exp(-1j * 2 * pi * f_mark * t);
space_osc = exp(-1j * 2 * pi * f_space * t);

% Multiply the audio by the oscillators (mixing it to baseband)
% Then use a fast moving-average filter to integrate over the symbol period
mark_pwr  = abs(filter(ones(1, Ns)/Ns, 1, audio .* mark_osc));
space_pwr = abs(filter(ones(1, Ns)/Ns, 1, audio .* space_osc));

% Compare the powers to get the raw bit stream at the audio sample rate
% (1 = Mark, 0 = Space)
raw_bits = mark_pwr > space_pwr;

%% 2. SYMBOL SYNCHRONIZATION & EARLY EXIT
best_bits  = [];
best_score = -inf;

% We still check the offsets, but all the heavy math is already done
for offset = 1:Ns
    
    % Subsample the raw bits at the current offset
    bits = raw_bits(offset : Ns : end);
    
    % Try to decode the payload
    try
        [~,~,~] = ax25_decode(bits);
        score = 100;   % perfect decode
    catch
        score = 0;
    end
    
    % Save the best result
    if score > best_score
        best_score = score;
        best_bits  = bits;
    end
    
    % 🔥 EARLY EXIT: Stop searching the exact instant we get a perfect decode
    if best_score == 100
        break; 
    end
end

% Fallback (if no perfect decode found, just return offset 1)
if isempty(best_bits)
    best_bits = raw_bits(1 : Ns : end);
end

bitstream = best_bits;

end