classdef KalmanTrackerSys < matlab.System
    % KalmanTrackerSys — Discrete Kalman Filter, state = [θ θ̇ α α̇ R Ṙ]
    % Full P-update (variable gain) — codegen-compatible (no dynamic indexing).
    % Angle-only warmup for first 5 frames until Doppler range buffer is valid.
    properties (Access = private, Nontunable)
        A_mat = zeros(6, 6, 'single')   % state transition — fixed after setup
        C_mat = zeros(3, 6, 'single')   % measurement      — fixed after setup
        Q_mat = zeros(6, 6, 'single')   % process noise    — fixed after setup
        R_mat = zeros(3, 3, 'single')   % meas noise       — fixed after setup
    end
    properties (Access = private)
        x_hat      = zeros(6, 1, 'single')  % state vector    — changes each step
        P_hat      = single(eye(6))         % covariance      — changes each step
        initialized = false                  % logical flag
        step_count  = int32(0)              % frame counter
    end

    methods (Access = protected)
        function setupImpl(obj)
            Ts = single(0.032);   % 512/16000 s

            obj.A_mat = single([1 Ts 0  0  0  0;
                                0  1 0  0  0  0;
                                0  0 1 Ts  0  0;
                                0  0 0  1  0  0;
                                0  0 0  0  1 Ts;
                                0  0 0  0  0  1]);

            obj.C_mat = single([1 0 0 0 0 0;
                                0 0 1 0 0 0;
                                0 0 0 0 1 0]);

            obj.Q_mat = single(diag([0.01  0.1  0.01  0.1  0.05  0.5]));
            obj.R_mat = single(diag([deg2rad(2)^2, deg2rad(2)^2, 2.56]));

            % Large initial uncertainty: range ±20 m, range-rate ±10 m/s
            obj.P_hat      = single(diag([1, 1, 1, 1, 400, 100]));
            obj.x_hat      = zeros(6, 1, 'single');
            obj.initialized = false;
            obj.step_count  = int32(0);
        end

        function [az, el, rng, vel] = stepImpl(obj, theta_r, alpha_r, range_r, valid)
            obj.step_count = obj.step_count + int32(1);
            % Doppler buffer needs ~5 frames (0.16 s) to fill
            range_ready = obj.step_count > int32(5);

            % Initialize state on first valid angular measurement
            if ~obj.initialized && valid > single(0.5)
                obj.x_hat = single([theta_r; 0; alpha_r; 0; single(35.0); 0]);
                obj.initialized = true;
            end

            % ── Predict ──────────────────────────────────────────────────
            x_pred = obj.A_mat * obj.x_hat;
            P_pred = obj.A_mat * obj.P_hat * obj.A_mat' + obj.Q_mat;

            % ── Update ───────────────────────────────────────────────────
            if valid > single(0.5)
                if range_ready
                    % Full 3-measurement update: [θ  α  R]
                    % All matrices are [3×6], [3×3] — fixed size for codegen
                    C3   = obj.C_mat;
                    R3   = obj.R_mat;
                    z3   = single([theta_r; alpha_r; range_r]);
                    S3   = C3 * P_pred * C3' + R3;          % [3×3]
                    K3   = P_pred * C3' / S3;               % [6×3]
                    inn3 = z3 - C3 * x_pred;
                    obj.x_hat = x_pred + K3 * inn3;
                    obj.P_hat = (eye(6,'single') - K3 * C3) * P_pred;
                else
                    % Angle-only update [θ  α] — hardcoded [2×6] for codegen
                    C2 = single([1 0 0 0 0 0;
                                 0 0 1 0 0 0]);             % [2×6]
                    R2 = single([obj.R_mat(1,1)        0;
                                 0         obj.R_mat(2,2)]); % [2×2]
                    z2   = single([theta_r; alpha_r]);
                    S2   = C2 * P_pred * C2' + R2;          % [2×2]
                    K2   = P_pred * C2' / S2;               % [6×2]
                    inn2 = z2 - C2 * x_pred;
                    obj.x_hat = x_pred + K2 * inn2;
                    obj.P_hat = (eye(6,'single') - K2 * C2) * P_pred;
                end
            else
                % Coast mode: no measurement
                obj.x_hat = x_pred;
                obj.P_hat = P_pred;
            end

            az  = obj.x_hat(1);
            el  = obj.x_hat(3);
            rng = max(single(1), obj.x_hat(5));
            vel = sqrt(obj.x_hat(2)^2 + obj.x_hat(4)^2) * single(111.0);
        end

        function resetImpl(obj)
            obj.x_hat       = zeros(6, 1, 'single');
            obj.P_hat       = single(diag([1, 1, 1, 1, 400, 100]));
            obj.initialized  = false;
            obj.step_count   = int32(0);
        end

        function [s1,s2,s3,s4] = getOutputSizeImpl(~)
            s1=[1 1]; s2=[1 1]; s3=[1 1]; s4=[1 1];
        end
        function [t1,t2,t3,t4] = getOutputDataTypeImpl(~)
            t1='single'; t2='single'; t3='single'; t4='single';
        end
        function [c1,c2,c3,c4] = isOutputComplexImpl(~)
            c1=false; c2=false; c3=false; c4=false;
        end
        function [f1,f2,f3,f4] = isOutputFixedSizeImpl(~)
            f1=true; f2=true; f3=true; f4=true;
        end
        function n = getNumOutputsImpl(~), n = 4; end
        function n = getNumInputsImpl(~),  n = 4; end
    end
end
