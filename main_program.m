%% IMPORTANT:
% Before running this script, open the scenario in CoppeliaSim, e.g
% Do not run simulation!
%   Author: Luís Louro, luislouro@algoritmi.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt
%   Copyright (C) 2025
%   2025/09/27


function main()
    [sim_interface,error] = simulator_interface();
    if error==1
        return
    end

    cleanup = onCleanup(@()myCleanupFun(sim_interface));
    sim_interface.start_simulation();

    [vehicle,error] = hunter_interface(sim_interface);
    if error==1
        return
    end

    timestep = sim_interface.get_simulation_timestep();

    Nsensors = 21;
    range = (180+90.0)*pi/180;
    [error,rob_W,rob_L,theta_obs] = vehicle.get_RobotCharacteristics(Nsensors,range);
    if error==1
        return
    end

    % parametros navegacao
    dt = timestep;
    N = length(theta_obs);
    Dtheta = theta_obs(2) - theta_obs(1);

    TOO_FAR = 500;
    beta1 = 10;
    beta2 = 45;
    Tau_obs = 1 / beta1;
    Q = 0.001;

    Tau_tar = 10 * dt;
    lambda_tar = 1/Tau_tar;
    d_reach = 60;

    d_reducao = 180;
    rep_min = 0.05;

    c_pot   = 100;
    c_v_obs = 2.0;
    c_v_tar = 2.0;
    V_obs   = 20;
    V_tar   = 60;
    sigma_v = 25;

    v_max = 60;
    v_min = 5;
    w_max = 1;

    % parametros rede neuronal
    tau_n = 20 * dt;
    h1 = -5;    h2 = -5;
    w11 = 10;   w22 = 10;
    w12 = -10;  w21 = -10;
    beta_n = 1;
    q_n = 0.08;
    g_n = @(u) 1 ./ (1 + exp(-beta_n * u));

    s_max   = 9.0;
    d_scale = 600.0;

    u1 = h1;
    u2 = h2;
    reached = [false, false];
    selected_target = 0;

    t_hist  = [];
    u1_hist = []; u2_hist = [];
    s1_hist = []; s2_hist = [];

    usar_target   = true;
    vel_dinamica  = true;
    view_dynamics = false;
    view_neurons  = false;
    plot_every    = 10;
    phi_plot = linspace(0, 2*pi, 361);
    step_count = 0;

    psi_obs = zeros(N,1);
    lambda_obs = zeros(N,1);
    sigma = zeros(N,1);
    fobs = zeros(N,1);
    inv_sqrt_e = 1 / sqrt(exp(1));

    fprintf('dt=%.3f, Tau_tar=%.3f (lambda=%.2f), Tau_obs=%.3f, tau_n=%.3f\n', ...
            dt, Tau_tar, lambda_tar, Tau_obs, tau_n);

    vrobot = 0.0;
    wrobot = 0.0;
    [~, ~, ~] = vehicle.set_velocity(wrobot,vrobot);

    vehicle.show_robot_path(true);
    show_obs = false;

    start = tic;
    told = -1;
    sim_interface.step_simulation();

    while ~all(reached)
        step_count = step_count + 1;
        [x, y, phi] = vehicle.set_velocity(wrobot,vrobot);
        dist = vehicle.get_DistanceSensorAquisition(show_obs);

        [XT1, YT1] = sim_interface.get_TargetPosition(1);
        [XT2, YT2] = sim_interface.get_TargetPosition(2);
        dist1 = hypot(XT1 - x, YT1 - y);
        dist2 = hypot(XT2 - x, YT2 - y);

        t_now = sim_interface.get_simulation_time();

        % rede neuronal
        if ~reached(1)
            s1 = s_max * exp(-dist1 / d_scale);
        else
            s1 = -10.0;
        end

        if ~reached(2)
            s2 = s_max * exp(-dist2 / d_scale);
        else
            s2 = -10.0;
        end

        du1 = (-u1 + h1 + s1 + w11*g_n(u1) + w12*g_n(u2)) / tau_n;
        du2 = (-u2 + h2 + s2 + w22*g_n(u2) + w21*g_n(u1)) / tau_n;
        u1 = u1 + dt*du1 + q_n*sqrt(dt)*randn();
        u2 = u2 + dt*du2 + q_n*sqrt(dt)*randn();

        t_hist(end+1)  = t_now;
        u1_hist(end+1) = u1;
        u2_hist(end+1) = u2;
        s1_hist(end+1) = s1;
        s2_hist(end+1) = s2;

        if u1 > 0 && u1 >= u2 && ~reached(1)
            selected_target = 1;
            XTARGET = XT1; YTARGET = YT1; dist_tar = dist1;
        elseif u2 > 0 && u2 > u1 && ~reached(2)
            selected_target = 2;
            XTARGET = XT2; YTARGET = YT2; dist_tar = dist2;
        else
            selected_target = 0;
            XTARGET = x; YTARGET = y; dist_tar = inf;
        end

        % repulsao (com atenuacao apenas atras do alvo)
        Fobs = 0;
        U_pot = 0;

        if selected_target ~= 0
            t_rep = max(0, min((dist_tar - d_reach) / (d_reducao - d_reach), 1));
            fator_rep = rep_min + (1 - rep_min) * t_rep;
        else
            fator_rep = 1;
        end

        for i = 1:N
            psi_obs(i) = phi + theta_obs(i);
            if isfinite(dist(i)) && dist(i) > 0 && dist(i) < TOO_FAR
                d_eff = max(dist(i) - rob_W, 0);
                f = 1;
                if selected_target ~= 0 && dist(i) > dist_tar
                    f = fator_rep;
                end
                lambda_obs(i) = beta1 * f * exp(-d_eff / beta2);
                sigma(i) = atan(tan(Dtheta/2) + rob_W / (rob_W + dist(i)));

                dphi = atan2(sin(-theta_obs(i)), cos(-theta_obs(i)));
                gauss = exp(-(dphi^2) / (2 * sigma(i)^2));

                fobs(i) = lambda_obs(i) * dphi * gauss;
                U_pot = U_pot + lambda_obs(i) * (sigma(i)^2) * (gauss - inv_sqrt_e);
            else
                lambda_obs(i) = 0;
                fobs(i) = 0;
            end
            Fobs = Fobs + fobs(i);
        end

        % atracao ao alvo
        if usar_target && selected_target ~= 0
            psi_tar = atan2(YTARGET - y, XTARGET - x);
            ftar = -lambda_tar * sin(phi - psi_tar);
        else
            psi_tar = phi;
            ftar = 0;
        end

        fstoch = sqrt(Q) * randn();
        ftotal = ftar + Fobs + fstoch;
        wrobot = max(-w_max, min(w_max, ftotal));

        % velocidade linear
        if vel_dinamica
            if ~any(lambda_obs > 0)
                alpha = -0.5;
            else
                alpha = atan(c_pot * U_pot) / pi;
            end

            w_obs = 0.5 + alpha;
            w_tar = 0.5 - alpha;

            c_obs_eff = c_v_obs * w_obs;
            c_tar_eff = c_v_tar * w_tar;

            dv_obs = -c_obs_eff * (vrobot - V_obs) * exp(-(vrobot - V_obs)^2 / (2 * sigma_v^2));
            dv_tar = -c_tar_eff * (vrobot - V_tar) * exp(-(vrobot - V_tar)^2 / (2 * sigma_v^2));
            dvdt   = dv_obs + dv_tar;

            vrobot = vrobot + dvdt * dt;
            vrobot = max(v_min, min(v_max, vrobot));
        else
            vrobot = v_max;
        end

        if selected_target == 0
            vrobot = 15;
        end

        % graficos
        if view_dynamics && (step_count == 1 || mod(step_count, plot_every) == 0)
            Fobs_plot = zeros(size(phi_plot));
            for i = 1:N
                if lambda_obs(i) > 0
                    dphi_p = atan2(sin(phi_plot - psi_obs(i)), cos(phi_plot - psi_obs(i)));
                    gauss_p = exp(-(dphi_p.^2) / (2 * sigma(i)^2));
                    Fobs_plot = Fobs_plot + lambda_obs(i) .* dphi_p .* gauss_p;
                end
            end
            if usar_target && selected_target ~= 0
                ftar_plot = -lambda_tar * sin(phi_plot - psi_tar);
            else
                ftar_plot = zeros(size(phi_plot));
            end
            Ftot_plot = ftar_plot + Fobs_plot;

            figure(1); clf; hold on; grid on;
            plot(phi_plot, Fobs_plot, '-', 'Color', [0.5 0.5 0.5]);
            plot(phi_plot, ftar_plot, '--', 'Color', [0.0 0.5 0.9]);
            plot(phi_plot, Ftot_plot, 'k-', 'LineWidth', 2);
            yline(0, 'b-');
            xline(mod(phi, 2*pi), 'm:');
            if selected_target ~= 0
                plot(mod(psi_tar, 2*pi), 0, 'o', 'MarkerSize', 7, ...
                     'MarkerFaceColor', (selected_target==1)*[1 0 0] + (selected_target==2)*[0 0.7 0]);
            end
            xlim([0 2*pi]);
            xticks([0 pi/2 pi 3*pi/2 2*pi]);
            xticklabels({'0', '\pi/2', '\pi', '3\pi/2', '2\pi'});
            xlabel('\phi'); ylabel('d\phi/dt');
            legend('F_{obs}', 'f_{tar}', 'f_{total}');
            title(sprintf('Dinamica Direcional (alvo %d)', selected_target));
            drawnow limitrate;
        end

        if view_neurons && (step_count == 1 || mod(step_count, plot_every) == 0)
            figure(2); clf;

            subplot(2, 1, 1); hold on; grid on;
            plot(t_hist, u1_hist, 'r-', 'LineWidth', 1.8);
            plot(t_hist, u2_hist, '-', 'Color', [0 0.65 0], 'LineWidth', 1.8);
            yline(0, 'k:');
            ylabel('u_i(t)');
            title(sprintf('Neuronios | u1=%.2f u2=%.2f alvo=%d', u1, u2, selected_target));
            legend('u_1 (vermelho)', 'u_2 (verde)');

            subplot(2, 1, 2); hold on; grid on;
            plot(t_hist, s1_hist, 'r--', 'LineWidth', 1.5);
            plot(t_hist, s2_hist, '--', 'Color', [0 0.65 0], 'LineWidth', 1.5);
            xlabel('t [s]');
            ylabel('s_i(t)');
            title(sprintf('Estimulos | d1=%.1f d2=%.1f', dist1, dist2));
            legend('s_1', 's_2');

            drawnow limitrate;
        end

        % verificar chegada
        if ~reached(1) && dist1 < d_reach
            reached(1) = true;
            disp('Alvo 1 (vermelho) alcancado');
        end
        if ~reached(2) && dist2 < d_reach
            reached(2) = true;
            disp('Alvo 2 (verde) alcancado');
        end

        if all(reached)
            vrobot = 0;
            wrobot = 0;
            vehicle.set_velocity(wrobot, vrobot);
            disp('Ambos os alvos alcancados');
            break;
        end

        sim_interface.step_simulation();
        time = toc(start);
        start = tic;
        t = sim_interface.get_simulation_time();
        if t == told
            sim_interface.terminate();
            disp('Simulation stopped');
            return
        end
        told = t;
        fprintf('t=%.2f  d1=%.1f  d2=%.1f  u1=%.2f  u2=%.2f  alvo=%d\n', ...
                t, dist1, dist2, u1, u2, selected_target);
    end
    sim_interface.terminate();
    disp('stop simulation')
end

function myCleanupFun(sim_interface)
    disp('stop simulation')
    sim_interface.terminate();
    return
end