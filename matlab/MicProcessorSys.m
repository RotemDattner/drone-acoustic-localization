classdef MicProcessorSys < matlab.System
    % MicProcessorSys — IIR Bandpass + FFT + Phase extraction
    % butter(3,[250 1200]/8000,'bandpass') — SOS coefficients hardcoded
    % for code generation (no extrinsic calls at compile/runtime).

    properties (Access = private, Nontunable)
        % Precomputed SOS matrix [3×6] — butter(3,[250 1200]/8000,'bandpass')
        sos = single([ ...
            1.0000000000,  0.0000000382, -1.0000119859,  1.0000000000, -1.6432488724,  0.6824734832; ...
            1.0000000000,  1.9999939880,  0.9999939880,  1.0000000000, -1.5704883966,  0.7423075945; ...
            1.0000000000, -1.9999940261,  0.9999940262,  1.0000000000, -1.9215034564,  0.9318383461])
        % Precomputed overall gain
        g = single(0.0046185990)
    end

    properties (Access = private)
        zi = zeros(2, 3, 'single')   % Direct Form II filter state [2×3]
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.zi = zeros(2, 3, 'single');
        end

        function psi_out = stepImpl(obj, sig_in, f_peak)
            % ── IIR Bandpass — Direct Form II SOS ────────────────────────
            x = real(single(sig_in)) * obj.g;
            for k = 1:3
                b0 = obj.sos(k,1);  b1 = obj.sos(k,2);  b2 = obj.sos(k,3);
                a1 = obj.sos(k,5);  a2 = obj.sos(k,6);
                y  = zeros(512, 1, 'single');
                for n = 1:512
                    w    = real(x(n) - a1*obj.zi(1,k) - a2*obj.zi(2,k));
                    y(n) = real(b0*w + b1*obj.zi(1,k) + b2*obj.zi(2,k));
                    obj.zi(2,k) = obj.zi(1,k);
                    obj.zi(1,k) = w;
                end
                x = y;
            end
            % ── FFT + phase at dominant frequency bin ─────────────────────
            X       = fft(double(x), 512);
            bin_idx = int32(max(1, min(256, round(double(f_peak) / (16000.0/512.0)) + 1)));
            psi_out = single(angle(X(bin_idx)));
        end

        function resetImpl(obj)
            obj.zi = zeros(2, 3, 'single');
        end

        function out = getOutputSizeImpl(~),     out = [1 1];      end
        function out = getOutputDataTypeImpl(~),  out = 'single';   end
        function out = isOutputComplexImpl(~),    out = false;      end
        function out = isOutputFixedSizeImpl(~),  out = true;       end
    end
end
