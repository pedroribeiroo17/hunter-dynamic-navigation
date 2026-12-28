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
    
    % Get time step value (normally dt=50ms)
    timestep = sim_interface.get_simulation_timestep();
    
    % This function returns relevant information about the mobile platform
    Nsensors = 21;              
    range = (180+90.0)*pi/180;
    [error,rob_W,rob_L,theta_obs] = vehicle.get_RobotCharacteristics(Nsensors,range);
    if error==1
        return
    end
    
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Initialize dynamics variables
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%----------- BEGIN YOUR CODE HERE ----------- %
    dt = timestep;
    N = length(theta_obs);
    Dtheta = theta_obs(2) - theta_obs(1);
    
    TOO_FAR = 500;                         % alcance considerado
    beta1 = 10;                            % força máxima
    beta2 = 45;                            % alcance que começa a sentir
    Tau_obs = 1 / beta1;                  %constante de tempo de evitamento
    Q = 0.001;   
    
    % Target (atração mais fraca para a repulsão dominar)
    Tau_tar = 20*dt;
    lambda_tar = 1/Tau_tar;
    d_reach = 50;
    
    % Parâmetros da função potencial para controlo de velocidade
    c_pot   = 100;                           % declive em alpha(phi)
    c_v_obs = 2.0;                         %ganho do atrator perto de obstáculos
    c_v_tar = 2.0;                        % ganho do atrator em espaço livre
    V_obs   = 20;                          %velocidade desejada com obstáculos
    V_tar   = 60;                          % velocidade desejada sem obstáculos 
    sigma_v = 25;                         %largura das gaussianas de velocidade 
    
    v_max = 60;                            % velocidade max
    v_min = 5;                            % velocidade min
    w_max = 1;                           % limite para direção
    
    %gráficos
    usar_target   = true;
    vel_dinamica  = true;
    view_dynamics = false;
    plot_every    = 10;                    % atualiza gráfico a cada N passos
    phi_plot = linspace(0, 2*pi, 361);
    step_count = 0;
    
    % Inicialização
    psi_obs = zeros(N,1);
    lambda_obs = zeros(N,1);
    sigma = zeros(N,1);
    fobs = zeros(N,1);
    inv_sqrt_e = 1 / sqrt(exp(1));
    
    fprintf('Params: dt=%.3f | Tau_tar=%.3f (lambda=%.2f) | Tau_obs=%.3f (beta1=%.1f, beta2=%.1f)\n', ...
            dt, Tau_tar, lambda_tar, Tau_obs, beta1, beta2);
    %%------------- END OF YOUR CODE -------------
    
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Initialize the mobile platform with zero speeds
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    vrobot = 0.0;
    wrobot = 0.0;
    [~, ~, ~] = vehicle.set_velocity(wrobot,vrobot);

    vehicle.show_robot_path(true);
    show_obs = false;
    
    itarget = 1;
    start = tic;
    told = -1;
    sim_interface.step_simulation();

    %%%---------------------- Start Robot Motion Behavior ---------------
    while itarget <= sim_interface.TARGET_Number
        step_count = step_count + 1;
        [x, y, phi] = vehicle.set_velocity(wrobot,vrobot);
        dist = vehicle.get_DistanceSensorAquisition(show_obs);
        [XTARGET,YTARGET] = sim_interface.get_TargetPosition(itarget);
        
        %%----------- BEGIN YOUR CODE HERE ----------- %
        % 1. Força repulsiva dos obstáculos + função potencial
        Fobs = 0;
        U_pot = 0;
        for i = 1:N
            psi_obs(i) = phi + theta_obs(i);
            
            % dist(i) > 0 evita tratar leituras 0 ou -1 como obstáculo colado
            if isfinite(dist(i)) && dist(i) > 0 && dist(i) < TOO_FAR
                % max(..., 0) garante que lambda_obs nunca ultrapassa beta1
                d_eff = max(dist(i) - rob_W, 0);
                lambda_obs(i) = beta1 * exp(-d_eff / beta2);
                sigma(i) = atan(tan(Dtheta/2) + rob_W / (rob_W + dist(i)));
                
                % phi - psi_obs(i) = -theta_obs(i) (com wrap para [-pi, pi])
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
        
        % 2. Força atratora do target
        psi_tar = atan2(YTARGET - y, XTARGET - x);
        dist_tar = hypot(XTARGET - x, YTARGET - y);
        if usar_target
            ftar = -lambda_tar * sin(phi - psi_tar);
        else
            ftar = 0;
        end
        
        % 3. Força estocástica e campo resultante
        fstoch = sqrt(Q) * randn();
        ftotal = ftar + Fobs + fstoch;
        
        % 4. Velocidade angular (limitada)
        wrobot = max(-w_max, min(w_max, ftotal));
        
        % 5. Velocidade linear dinâmica via função potencial
        if vel_dinamica
            % Em espaço livre (nenhum sensor < TOO_FAR), alpha = -0.5 v vai para V_tar
            if ~any(lambda_obs > 0)
                alpha = -0.5;
            else
                alpha = atan(c_pot * U_pot) / pi;   % entre -0.5 e +0.5
            end
            
            w_obs = 0.5 + alpha;                % tende para 1 com obstáculos (U_pot > 0)
            w_tar = 0.5 - alpha;                % tende para 1 em espaço livre (U_pot < 0)
            
            c_obs_eff = c_v_obs * w_obs;
            c_tar_eff = c_v_tar * w_tar;
            
            dv_obs = -c_obs_eff * (vrobot - V_obs) * exp(-(vrobot - V_obs)^2 / (2 * sigma_v^2));
            dv_tar = -c_tar_eff * (vrobot - V_tar) * exp(-(vrobot - V_tar)^2 / (2 * sigma_v^2));
            dvdt   = dv_obs + dv_tar;
            
            vrobot = vrobot + dvdt * dt;
            vrobot = max(v_min, min(v_max, vrobot));
        else
            alpha = -0.5;
            vrobot = v_max;
        end
        
        % Gráfico sobreposto (F_obs, f_tar e f_total no mesmo plot)
        if view_dynamics && (step_count == 1 || mod(step_count, plot_every) == 0)
            Fobs_plot = zeros(size(phi_plot));
            for i = 1:N
                if lambda_obs(i) > 0
                    dphi_p = atan2(sin(phi_plot - psi_obs(i)), cos(phi_plot - psi_obs(i)));
                    gauss_p = exp(-(dphi_p.^2) / (2 * sigma(i)^2));
                    Fobs_plot = Fobs_plot + lambda_obs(i) .* dphi_p .* gauss_p;
                end
            end
            
            if usar_target
                ftar_plot = -lambda_tar * sin(phi_plot - psi_tar);
            else
                ftar_plot = zeros(size(phi_plot));
            end
            Ftot_plot = ftar_plot + Fobs_plot;
            
            phi_wrap = mod(phi, 2*pi);
            psi_tar_wrap = mod(psi_tar, 2*pi);
            
            figure(1); clf; hold on; grid on;
            plot(phi_plot, Fobs_plot, '-',  'Color', [0.75 0.75 0.75], 'LineWidth', 1.0); % obstáculos
            plot(phi_plot, ftar_plot, '--', 'Color', [0.45 0.85 1.0],  'LineWidth', 1.2); % alvo
            plot(phi_plot, Ftot_plot, 'w-', 'LineWidth', 2.4);                            % resultante
            
            yline(0, 'b-', 'LineWidth', 1.0);
            xline(phi_wrap, 'c:', 'LineWidth', 1.3);
            plot(psi_tar_wrap, 0, 'yo', 'MarkerSize', 6, 'MarkerFaceColor', 'y');
            
            xlim([0 2*pi]);
            xticks([0 pi/2 pi 3*pi/2 2*pi]);
            xticklabels({'0', '\pi/2', '\pi', '3\pi/2', '2\pi'});
            xlabel('\phi');
            ylabel('d\phi/dt');
            legend('F_{obs}(\phi) (obstáculos)', 'f_{tar}(\phi) (alvo)', ...
                   'f_{total}(\phi) (resultante)', 'Location', 'best');
            title('Dinâmica Resultante (F_{obs}, f_{tar} e f_{total})');
            drawnow limitrate;
        end
        
        % 6. Verificar se atingiu o target
        if usar_target && dist_tar < d_reach
            fprintf('>>> chegou ao target %d reached!\n', itarget);
            if itarget == sim_interface.TARGET_Number
                vrobot = 0;
                wrobot = 0;
                vehicle.set_velocity(wrobot, vrobot);

                break;
            else
                itarget = itarget + 1;
            end
        end
        %%------------- END OF YOUR CODE -------------
        
        sim_interface.step_simulation();
        time = toc(start);
         if time < 0.05
             pause(0.05 - time);
         end
        start = tic;
        t = sim_interface.get_simulation_time();
        if t == told
            sim_interface.terminate();
            disp("Simulation stopped");
            return
        end
        told = t;
        fprintf('Simulation time: %.2f [s]\n', t);
    end
    sim_interface.terminate();
    disp('stop simulation')
end

function myCleanupFun(sim_interface)
    disp('stop simulation')
    sim_interface.terminate();
    return
end