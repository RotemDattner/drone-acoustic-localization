classdef GeometrySolverSys < matlab.System
    % GeometrySolverSys — Phase differences → Azimuth, Elevation, Range
    properties (Access = private)
        f_hist  = zeros(5, 1, 'single')   % Doppler frequency history
        t_hist  = zeros(5, 1, 'single')   % time history
        buf_idx = int32(0)                % circular buffer index
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.f_hist  = zeros(5, 1, 'single');
            obj.t_hist  = zeros(5, 1, 'single');
            obj.buf_idx = int32(0);
        end

        function [theta, alpha, range_est, valid] = stepImpl(obj, psi_xp, psi_xm, psi_yp, psi_ym, f_drone, t)
            c = single(343.0);
            d = c / (2.0 * single(1200.0));   % 0.14292 m

            % Phase differences — protected from wrapping
            dpsi_x = atan2(sin(psi_xm - psi_xp), cos(psi_xm - psi_xp));
            dpsi_y = atan2(sin(psi_ym - psi_yp), cos(psi_ym - psi_yp));

            % TDoA
            dt_x = dpsi_x / (2.0 * single(pi) * f_drone);
            dt_y = dpsi_y / (2.0 * single(pi) * f_drone);

            % Azimuth [deg]
            theta = single(rad2deg(double(atan2(dt_y, dt_x))));

            % Elevation [deg]
            arg   = max(single(-1), min(single(1), (c * sqrt(dt_x^2 + dt_y^2)) / d));
            alpha = single(rad2deg(double(acos(double(arg)))));

            % Range via Doppler rate (CPA method)
            obj.buf_idx = mod(obj.buf_idx, int32(5)) + int32(1);
            obj.f_hist(obj.buf_idx) = f_drone;
            obj.t_hist(obj.buf_idx) = single(t);

            prev_idx = mod(obj.buf_idx, int32(5)) + int32(1);
            dt_win   = obj.t_hist(obj.buf_idx) - obj.t_hist(prev_idx);
            df_win   = obj.f_hist(obj.buf_idx) - obj.f_hist(prev_idx);

            if single(t) > single(0.15) && abs(dt_win) > single(1e-4) && abs(df_win) > single(0.05)
                dfdt     = df_win / dt_win;
                % Doppler-compensated v_perp: R = f*v_perp^2 / (c*|df/dt|)
                % v_r estimated from Doppler shift: v_r = c*(f0-f)/f
                f0_nom   = single(550.0);   % nominal drone frequency [Hz]
                v_drone  = single(25.0);    % assumed total speed [m/s]
                v_r_est  = c * (f0_nom - f_drone) / max(f_drone, single(1.0));
                v_r_est  = max(-v_drone, min(v_drone, v_r_est));  % clamp to ±v_drone
                v_perp2  = max(single(1.0), v_drone^2 - v_r_est^2);
                range_est = max(single(5), min(single(150), ...
                    abs(f_drone * v_perp2 / (c * abs(dfdt) + single(1e-6)))));
            else
                range_est = single(30.0);
            end

            % Validity flag
            valid = single((abs(dt_x) > single(1e-7)) | (abs(dt_y) > single(1e-7)));
        end

        function resetImpl(obj)
            obj.f_hist  = zeros(5, 1, 'single');
            obj.t_hist  = zeros(5, 1, 'single');
            obj.buf_idx = int32(0);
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
        function n = getNumInputsImpl(~),  n = 6; end
    end
end
