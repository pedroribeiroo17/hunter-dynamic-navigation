classdef hunter_interface < handle
    %   Hunter_interface Interface to a simulated robot in CoppeliaSim simulator
    %   Author: Luís Louro, luislouro@algoritmi.uminho.pt
    %           Estela Bicho, estela.bicho@dei.uminho.pt
    %   % Copyright (C) 2025
    %   2025/09/27

    properties (Access = private)
        client
        sim
        hunter_handle
        scripthunterHandle
        motorLeftSteer
        motorRightSteer
        motorLeft
        motorRight
        S1_VS1_handle
        S1_VS2_handle
        S2_VS1_handle
        S2_VS2_handle
        Sick_S300_front_handle
        scriptLIDARHandle

        S1_maxDist
        S2_maxDist
        unknown_sector_method
        world_ref_handle

        robot_shape_handle
        robot_ref_handle
        obstacles_lim
        nr_sectors
        theta_obs
        theta_obs_2pi
        x_sensor_final
        y_sensor_final
        b_sensor_i
        in_veh_dist
        L
        W
        H
        displc
        %distance from steering wheel to the vehicle rotation center

        m0      %transform from WORLD frame to frame 0(robot rear axle center)
        m1      %transform from WORLD frame to frame 1(S1 VS1 frame)
        m2      %transform from WORLD frame to frame 2(S1 VS2 frame)

        m1_pos
        m1_ori
        m2_pos
        m2_ori

        m01  %transform from frame 0 to frame 1
        m02  %transform from frame 0 to frame 2
        m03  %transform from frame 0 to frame 3
        m04  %transform from frame 0 to frame 4
    end

    properties
        auxDataS1VS1
        auxDataS1VS2
        DEFAULT_DETECTION_RANGE = 2*pi;
        Dwheels         %Bitola - distância entre rodas esq-dir (m)
        Daxles          %Distância entre eixos (m)
        RadiusWheels    %Raio da rodas (m) 
        MaxSteerAngle   %Máxima rotação do steer (m)
    end

    methods
        function [obj,error] = hunter_interface(sim_obj)
            error = 0;

            obj.client = sim_obj.get_connection();
            obj.sim = obj.client.require('sim');

            %% Get objects handles
            obj.world_ref_handle = -1;

            obj.hunter_handle = obj.sim.getObject('/Hunter2');
            if (obj.hunter_handle==-1)
                disp('ERROR: Failed getting hunter handle');
                error = 1;
                return;
            end
            obj.scripthunterHandle=obj.sim.getScript(obj.sim.scripttype_childscript,obj.hunter_handle);
            if (obj.scripthunterHandle==-1)
                disp('ERROR: Failed getting script hunter handle ');
                error = 1;
                return;
            end

            obj.robot_shape_handle = obj.sim.getObject('/robot_bounding_box');
            if (obj.robot_shape_handle==-1)
                disp('ERROR: Failed getting robot_bounding_box handle ');
                error=1;
                return;
            end

            obj.motorLeft = obj.sim.getObject('/left_rear_joint');
            if (obj.motorLeft==-1)
                disp('ERROR: Failed getting front left motor handle ');
                error = 1;
                return;
            end

            obj.motorRight = obj.sim.getObject('/right_rear_joint');
            if (obj.motorRight==-1)
                disp('ERROR: Failed getting front right motor handle ');
                error = 1;
                return;
            end

            obj.motorLeftSteer = obj.sim.getObject('/front_steer_left_joint');
            if (obj.motorLeftSteer==-1)
                disp('ERROR: Failed getting front left steer handle ');
                error = 1;
                return;
            end

            obj.motorRightSteer = obj.sim.getObject('/front_steer_right_joint');
            if (obj.motorRightSteer==-1)
                disp('ERROR: Failed getting front right steer handle ');
                error = 1;
                return;
            end

            obj.Sick_S300_front_handle = obj.sim.getObject('/VelodyneVPL16');
            if (obj.Sick_S300_front_handle==-1)
                disp('ERROR: Failed getting Velodyne handle ');
                error = 1;
                return;
            end

            obj.scriptLIDARHandle=obj.sim.getScript(obj.sim.scripttype_childscript,obj.Sick_S300_front_handle);
            if (obj.scriptLIDARHandle==-1)
                disp('ERROR: Failed getting Velodyne script handle ');
                error = 1;
                return;
            end

            obj.S1_VS1_handle = obj.sim.getObject('/Velodyne_sensor1');
            if (obj.S1_VS1_handle==-1)
                disp('ERROR: Failed getting SICK_S300_sensor1_front handle ');
                error = 1;
                return;
            end

            obj.S1_VS2_handle = obj.sim.getObject('/Velodyne_sensor2');
            if (obj.S1_VS2_handle==-1)
                disp('ERROR: Failed getting SICK_S300_sensor2_front handle ');
                error = 1;
                return;
            end

            obj.robot_ref_handle = obj.sim.getObject('/Robot_ref');
            if (obj.robot_ref_handle==-1)
                disp('ERROR: Failed getting Robot_ref handle ');
                error = 1;
                return;
            end

            %% Parameters
            obj.Daxles = 0.65;     %Distância entre eixos (m)
            obj.Dwheels = 0.605;     %Bitola - distância entre rodas (esq-dir) (m)
            obj.RadiusWheels = 0.330/2;  %Raio da rodas v(m)
            obj.MaxSteerAngle=0.5759;   %Máximo steer


            % Get vehicle size:
            localxMinMax = [0,0];
            localyMinMax = [0,0];
            localzMinMax = [0,0];

            localxMinMax(1) = obj.sim.getObjectFloatParam(obj.robot_shape_handle, obj.sim.objfloatparam_objbbox_min_x);

            localyMinMax(1) = obj.sim.getObjectFloatParam(obj.robot_shape_handle, obj.sim.objfloatparam_objbbox_min_y);

            localzMinMax(1) = obj.sim.getObjectFloatParam(obj.robot_shape_handle, obj.sim.objfloatparam_objbbox_min_z);

            localxMinMax(2) = obj.sim.getObjectFloatParam(obj.robot_shape_handle, obj.sim.objfloatparam_objbbox_max_x);

            localyMinMax(2) = obj.sim.getObjectFloatParam(obj.robot_shape_handle, obj.sim.objfloatparam_objbbox_max_y);

            localzMinMax(2) = obj.sim.getObjectFloatParam(obj.robot_shape_handle, obj.sim.objfloatparam_objbbox_max_z);

            xSize = localxMinMax(2) - localxMinMax(1);
            ySize = localyMinMax(2) - localyMinMax(1);
            zSize = localzMinMax(2) - localzMinMax(1);

            % get displacement in xx
            pos = obj.sim.getObjectPosition( obj.robot_shape_handle, obj.robot_ref_handle);

            obj.displc = abs(pos{1});

            % ensure x size is the Len of the vehicle
            if xSize < ySize
                temp = ySize;
                ySize = xSize;
                xSize = temp;
            end

            obj.L = xSize;      %in m
            obj.W = ySize;      %in m
            obj.H = zSize;      %in m

            obj.S1_maxDist = obj.sim.getFloatSignal('Velodyne_maxDist');

            m1_pos = obj.sim.getObjectPosition( obj.S1_VS1_handle, obj.robot_ref_handle);
            %obj.m1_pos = cell2mat(m1_pos)
            obj.m1_pos = str2double(string(m1_pos));
            m1_ori = obj.sim.getObjectOrientation( obj.S1_VS1_handle, obj.robot_ref_handle);
            obj.m1_ori = str2double(string(m1_ori));
            obj.sim.readVisionSensor(obj.S1_VS1_handle);

            m2_pos = obj.sim.getObjectPosition( obj.S1_VS2_handle, obj.robot_ref_handle);
            obj.m2_pos = str2double(string(m2_pos));
            m2_ori = obj.sim.getObjectOrientation( obj.S1_VS2_handle, obj.robot_ref_handle);
            obj.m2_ori = str2double(string(m2_ori));
            obj.sim.readVisionSensor(obj.S1_VS2_handle);


        end

        function [theta_left,theta_right,wleft,wright] = inv_kinematics_ack(obj, wrobot, vrobot)
            %obj.Daxles = 0.65;     %Distância entre eixos (m)
            %obj.Dwheels = 0.605;     %Bitola - distância entre rodas (esq-dir) (m)
            %obj.RadiusWheels = 0.16;  %Raio da rodas v(m)
            %obj.MaxSteerAngle=0.5759;   %Máximo steer

            vrobot = vrobot*0.01;   %convert cm->m
                
            k=0;
            phi_i=0;
            phi_o=0;
            
            if wrobot==0 
                phi_i=0;
            else
                radius = (vrobot/wrobot);
                k = wrobot / abs(wrobot);
                if (abs(radius)-obj.Daxles) < 0 
                    phi_i = k * obj.MaxSteerAngle;
                    phi_o = k * obj.MaxSteerAngle;
                    
                else
                    phi_i=atan(obj.Daxles/(radius-obj.Dwheels/2));
                    phi_o=atan(obj.Daxles/(radius+obj.Dwheels/2));
                    
                    %if vLinear < 0 or radius<0 then
                    if radius<0 
                        phi_i=phi_i*(-1);
                        phi_o=phi_o*(-1);
                    end
                    
                    phi_i=k*phi_i;
                    phi_o=k*phi_o;
                end
             
            end
            theta_left = -phi_o;
            theta_right = phi_i;
            
            wleft=-(vrobot/obj.RadiusWheels);
            wright=-(vrobot/obj.RadiusWheels);
        end

        function  [x, y, phi] = set_velocity(obj, wrobot, vrobot)
            %% Set vehicle velocity
            [theta_left,theta_right,wLeft,wRight] = obj.inv_kinematics_ack(wrobot, vrobot);

            obj.sim.setJointTargetPosition(obj.motorLeftSteer, theta_left);
            obj.sim.setJointTargetPosition(obj.motorRightSteer, theta_right);

            obj.sim.setJointTargetVelocity(obj.motorLeft,wLeft);
            obj.sim.setJointTargetVelocity(obj.motorRight,wRight);
            
            % Get pose
            [x, y, phi] = get_vehicle_pose(obj);

        end

        function  [x, y, phi] = set_position(obj, xpos, ypos,zpos) %wrobot - rad/s; vrobot - cm/s
            %% Set vehicle velocity
            

            obj.sim.setObjectPosition(obj.LeftMotorHandle, wLeft);
            
        
        end

        function [x, y, phi] = get_vehicle_pose(obj)
            % Get pose
            % x and y in cm
            % phi in rad
            robot_pos = obj.sim.getObjectPosition(obj.robot_ref_handle, obj.world_ref_handle);

            robot_ori = obj.sim.getObjectOrientation(obj.robot_ref_handle, obj.world_ref_handle);

            x = robot_pos{1}*100;   %cm
            y = robot_pos{2}*100;   %cm
            phi = robot_ori{3};     %rad/s
        end

        function [x, y, phi] = get_vehicle_pose2pi(obj)
            [x, y, phi] = get_vehicle_pose(obj);
            phi = rem(phi + 2*pi, 2*pi);
        end

        function [erro,rob_W,rob_L,theta_obs] = get_RobotCharacteristics(obj,Nsensors,range)
            erro = 0;
            % Setup number of sectors for obstacles detection.
            %   Set the method of dealing with occluded sectors (either 'inf' or 'max')
              
            [erro, theta_obs] = setup_obstacles(obj,Nsensors, range, 'inf');
            
            if erro==0

                [rob_W, rob_L, rob_H] = get_robot_dimension(obj);
                %Convertido para cm no get_robot_dimension
            end
        end

        function [error,theta_obs] = setup_obstacles(obj, nr_sectors, detection_range, occluded_method)
            error = 0;
            obj.unknown_sector_method = inf;
            if nargin >= 3
                if ~isfloat(detection_range)
                    error = 1;
                    disp('detection_range paramter must be a double or single value, e.g. 2*pi. Leave empty for default');
                    return;
                end
                detection_range_ = detection_range;
            else
                detection_range_ = obj.DEFAULT_DETECTION_RANGE;
            end
            if nargin >= 3
                if strcmp(occluded_method, 'inf')
                    obj.unknown_sector_method = inf;
                elseif strcmp(occluded_method, 'max')
                    obj.unknown_sector_method = obj.S1_maxDist * 1.1;
                else
                    error = 1;
                    disp(['unknown argument: ' occluded_method]);
                    return;
                end
            end

            % enforce some options
            if nr_sectors <= 0
                error = 1;
                disp('Invalid number of sectors. Value should be higher than 0');
            end
            if rem(nr_sectors, 2) == 0
                error = 1;
                disp('Invalid number of sectors. Value should be odd');
            end

            % angular difference between to sectors
            % consider detetion range to be the full circle, or given
            % parameter
            %detection_range_ = 2*pi;   % see parameter and default value
            delta_theta_obs = detection_range_/nr_sectors;
            obj.nr_sectors = nr_sectors;

            %store sectors angles limits (start angle and end angle )
            obj.obstacles_lim = -detection_range_/2.0 + (0:1:nr_sectors) * delta_theta_obs;
            obj.obstacles_lim = obj.obstacles_lim';

            % sectors center
            theta_obs = -detection_range_/2.0 + delta_theta_obs/2.0 + (0:1:nr_sectors-1) * delta_theta_obs;
            theta_obs = round(theta_obs,6)';
            obj.theta_obs = theta_obs;
            obj.theta_obs_2pi = convert_pi_2pi(obj,theta_obs);

            obj.x_sensor_final = 30*cos(obj.theta_obs);
            obj.y_sensor_final = 30*sin(obj.theta_obs);
            obj.b_sensor_i = 0;

            %precompute transform matrices
            % R = rotx(alpha) * roty( beta ) * rotz(gamma);
            R = rotx(obj.m1_ori(1)) * roty( obj.m1_ori(2) ) * rotz(obj.m1_ori(3));
            obj.m01 = [ R obj.m1_pos'; 0 0 0 1];

            R = rotx(obj.m2_ori(1)) * roty( obj.m2_ori(2) ) * rotz(obj.m2_ori(3));
            obj.m02 = [ R obj.m2_pos'; 0 0 0 1];

            % compute distance from center to vehicle's margins
            % compute only for one side, the other can be mirrored
            psi = theta_obs( theta_obs < 0 );

            % 'a' stores the distances from center of rotation
            % perpendicular to robot margins
            % 'theta' are the angles between theta_obs and the same
            % perpendicular
            % 'd' is the effective distance from center of rotation to
            % robot margin, at the angle given by the theta_obs
            a = zeros(size(psi));
            theta = a;
            %d = a;

            % rear perpendicular distance
            a1 = obj.L/2 - obj.displc;
            % side perpendicular distance
            a2 = obj.W/2;

            % angle of the rear right vehicle corner
            alfa1 = atan(a2/a1);
            beta1 = - (pi - alfa1);

            % angle of the front right corner
            alfa2 = atan( (obj.L/2 + obj.displc ) / a2);
            beta2 = - (pi/2 - alfa2);

            % Indexs of the several branches
            cond_1_idx = psi < beta1;
            cond_2_idx = (beta1 <= psi) & (psi < beta2);
            cond_3_idx = psi >= beta2;

            % Fill up 'a'
            a(cond_1_idx) = obj.L/2 - obj.displc; %same as a1
            a(cond_2_idx) = obj.W/2;    %same as a2
            a(cond_3_idx) = obj.L/2 + obj.displc;

            % compute thetas
            theta(cond_1_idx) = pi - abs(psi(cond_1_idx));
            theta(cond_2_idx) = abs( abs(psi(cond_2_idx)) - pi/2 );
            theta(cond_3_idx) = abs( psi(cond_3_idx) );

            % finally 'd'
            d = a./cos(theta);

            % properly fill the array to use in future computations
            obj.in_veh_dist = zeros(size(obj.theta_obs));
            % right side


            aux = (obj.nr_sectors-1)/2;

            obj.in_veh_dist(1:aux) = d;

            % front center
            obj.in_veh_dist((obj.nr_sectors-1)/2 + 1) = obj.L/2 + obj.displc;

            % right side
            obj.in_veh_dist((obj.nr_sectors-1)/2 + 2 : end) = flipud(d);

        end

        function trigger_obstacles(obj)
            [r_S1V1, u_S1V1, auxDataS1VS1] = obj.sim.readVisionSensor(obj.S1_VS1_handle);
            obj.auxDataS1VS1 = str2double(string(auxDataS1VS1)); 
  
            [r_S1V2, u_S1V2, auxDataS1VS2] = obj.sim.readVisionSensor(obj.S1_VS2_handle);
            obj.auxDataS1VS2 = str2double(string(auxDataS1VS2)); 

        end

        function distances = get_DistanceSensorAquisition(obj, show_obs)
            

            % --- Atualizar obstáculos ---
            obj.trigger_obstacles();
        
            % --- Flags de visualização ---
            show_obstacles = nargin >= 2 && show_obs ~= 0;
        
            % --- Inicializar distâncias ---
            distances = ones(obj.nr_sectors,1) * obj.unknown_sector_method;
        
            % --- Tamanho dos dados ---
            vs_size = obj.auxDataS1VS1(1);
        
            % --- Dados dos sensores (2 sensores apenas) ---
            sensors = {
                reshape(obj.auxDataS1VS1(3:end), [4,vs_size])
                reshape(obj.auxDataS1VS2(3:end), [4,vs_size])
            };
            mats = {obj.m01, obj.m02};
        
            % --- Transformar para coordenadas globais ---
            pos = zeros(4, vs_size*2);
            for s = 1:2
                V = sensors{s};
                M = mats{s};
                pos(:, (s-1)*vs_size + (1:vs_size)) = M * [V(1:3,:); ones(1,vs_size)];
            end
        
            % --- Converter para polares ---
            [theta, ~] = cart2pol(pos(1,:), pos(2,:));
            theta = wrapToPi(theta);
        
            % --- Loop sobre pares de pontos ---
            for i = 10:(numel(theta)-10)
                angle_min = min(theta(i-1), theta(i));
                angle_max = max(theta(i-1), theta(i));
        
                % Corrigir caso que atravessa -pi/pi
                if angle_max - angle_min > pi
                    angle_min2 = convert_pi_2pi(obj, angle_max);
                    angle_max2 = convert_pi_2pi(obj, angle_min);
                    validIdx = obj.theta_obs_2pi > angle_min2 & obj.theta_obs_2pi < angle_max2;
                else
                    validIdx = obj.theta_obs > angle_min & obj.theta_obs < angle_max;
                end
        
                if ~any(validIdx), continue; end
        
                % --- Calcular interseções ---
                [xI, yI] = computeIntersection(obj, pos(:,i-1), pos(:,i), find(validIdx));
        
                % --- Atualizar distâncias mínimas ---
                distTemp = hypot(xI, yI);
                distances(validIdx) = min(distances(validIdx), distTemp);
            end
        
            % --- Mostrar obstáculos ---
            if show_obstacles
                [X,Y]  = pol2cart(obj.theta_obs, distances);
                [X1,Y1] = pol2cart(obj.theta_obs, obj.in_veh_dist);
                dat = reshape([X,Y,X1,Y1,zeros(obj.nr_sectors,1)]',1,[]);
                obj.sim.callScriptFunction("show_sectors_lines_function",obj.scriptLIDARHandle,[],dat',[],[]);
            end
        
        
            % --- Ajustar distâncias finais (cm, mínimo 0) ---
            distances = (distances - obj.in_veh_dist)*100;
            distances(distances < 0) = 0;

            %%Old version
            % obj.trigger_obstacles()
            % 
            % 
            % show_obstacles = false;
            % show_sectors_limits = false;
            % if nargin >= 2
            %     if show_obs ~= 0
            %         show_obstacles = true;
            %     end
            % end
            % if nargin >= 3
            %     if show_limits ~= 0
            %         show_sectors_limits = true;
            %     end
            % end
            % 
            % % Inf was returned when a sector was ocluded by the physical disposition of the laser scanners in the vehicle
            % % and some obstacle did not allow the scanner to detect obstacles in other sectors.
            % % NOTICE: with this configuration, there is no way to tell whether there is an obstacle or not. We can't know.
            % 
            % % For now, a finit value will be returned. Nevertheless, behavior might change in future (returning again inf) if we
            % % see that we must know that in such sectors it is impossible to tell whether there is an obstacle or not.
            % 
            % distances = ones(obj.nr_sectors, 1) * obj.unknown_sector_method;
            % % times 1.1 to ensure distance higher than the laser
            % % scanner reach
            % 
            % % need for error check: all sensors must be 1 pixel height
            % % all sensors must have same width
            % 
            % % size of incoming data, i.e. the number of steps provided by
            % % sensors
            % vs_size = obj.auxDataS1VS1(1);
            % 
            % % get the obstacle position (relative to its own sensor)
            % vect1 = reshape(obj.auxDataS1VS1(3:end), [4,vs_size]);
            % vect2 = reshape(obj.auxDataS1VS2(3:end), [4,vs_size]);
            % 
            % % positions [x y z 1]' for all obstacles (merge of sensors)
            % pos = zeros(4, vs_size*2);
            % 
            % for i = 1:vs_size
            %     pos( :, i)  = obj.m01 * [vect1(1:3, i);1];
            %     pos( :, i+vs_size)  = obj.m02 * [vect2(1:3, i);1];
            % end
            % 
            % % convert to polar coordinates
            % [theta, rho] = cart2pol(pos(1,:), pos(2,:));
            % 
            % % ensure values are within [-pi pi]
            % theta = theta - 2*pi*floor( (theta+pi)/(2*pi) );
            % 
            % 
            % final = floor(size(theta,2));
            % 
            % % map each obstacle to the pre-define sectors
            % for i = 10:final-10  
            % 
            %     if(theta(i-1)<theta(i))
            %         angle_min = theta(i-1);
            %         angle_max = theta(i);
            %     else
            %         angle_min = theta(i);
            %         angle_max = theta(i-1);
            %     end
            % 
            %     %resolu��o do problema quando angle_min pr�ximo de -pi e
            %     %angle_max pr�ximo de pi
            %     if angle_max-angle_min>pi
            %         % o m�ximo e o m�nimo alteram quando mudamos para 0 e
            %         % 2pi
            %         angle_min_2pi = convert_pi_2pi(obj,angle_max);
            %         angle_max_2pi = convert_pi_2pi(obj,angle_min);
            %         Index = find(obj.theta_obs_2pi<angle_max_2pi & obj.theta_obs_2pi>angle_min_2pi);
            %     else
            %         Index = find(obj.theta_obs<angle_max & obj.theta_obs>angle_min);
            %     end
            %     [lin2,col2] = size(Index);
            %     for k=1:lin2
            %         j = Index(k);
            %         if(pos(1,i)-pos(1,i-1)==0) %recta vertical do obst�culo x1-x0=0
            %             m_sensor_i= (obj.y_sensor_final(j)-0)/(obj.x_sensor_final(j)-0);
            %             b_recta_i = pos(1,i);
            % 
            %             x_interception = b_recta_i;
            %             y_interception = (m_sensor_i*x_interception)+obj.b_sensor_i;
            %         elseif(obj.x_sensor_final(j)-0==0) %sensor da frente em que x1-x0=0
            %             m_recta_i = (pos(2,i)-pos(2,i-1))/(pos(1,i)-pos(1,i-1));
            %             b_recta_i = pos(2,i)-m_recta_i*pos(1,i);
            % 
            %             x_interception = 0;
            %             y_interception = (m_recta_i*x_interception)+b_recta_i;
            %         else  %outros casos
            %             m_sensor_i= (obj.y_sensor_final(j)-0)/(obj.x_sensor_final(j)-0);
            %             m_recta_i = (pos(2,i)-pos(2,i-1))/(pos(1,i)-pos(1,i-1));
            %             b_recta_i = pos(2,i)-m_recta_i*pos(1,i);
            % 
            %             x_interception = (b_recta_i-obj.b_sensor_i)/(m_sensor_i-m_recta_i);
            %             y_interception = (m_sensor_i*x_interception)+obj.b_sensor_i;
            % 
            %         end
            %         distance = sqrt((x_interception)^2+(y_interception)^2);
            % 
            %         if distance < distances(j)
            %             distances(j) = distance;
            %         end
            %     end
            % end
            % 
            % if show_obstacles
            %     [X,Y] = pol2cart(obj.theta_obs, distances);
            %     [X1,Y1] = pol2cart(obj.theta_obs, obj.in_veh_dist);
            %     dat = [X,Y,X1,Y1,zeros(obj.nr_sectors,1)];
            %     dat = reshape(dat', 1, numel(dat));
            %     obj.sim.callScriptFunction("show_sectors_lines_function",obj.scriptLIDARHandle,[],dat',[],[]);
            % 
            % end
            % 
            % % return the distances from vehicle bounding box
            % distances = (distances - obj.in_veh_dist)*100;        %cm
            % % ensure distances are not smaller than vehicle itself
            % distances( distances < 0 ) = 0;
        end
        
        
        %% ================== Função auxiliar ==================
        function [xI, yI] = computeIntersection(obj, p0, p1, idx)
            % Coords dos sensores
            xs = obj.x_sensor_final(idx);
            ys = obj.y_sensor_final(idx);
        
            dx = p1(1) - p0(1);
            dy = p1(2) - p0(2);
        
            if dx == 0
                % Obstáculo vertical
                m_s = ys ./ xs;
                xI = p0(1);
                yI = m_s .* xI + obj.b_sensor_i;
            elseif all(xs==0)
                % Sensor frontal vertical
                m_r = dy/dx;
                b_r = p1(2) - m_r*p1(1);
                xI = 0;
                yI = m_r*xI + b_r;
            else
                % Caso geral
                m_s = ys ./ xs;
                m_r = dy/dx;
                b_r = p1(2) - m_r*p1(1);
                xI = (b_r - obj.b_sensor_i) ./ (m_s - m_r);
                yI = m_s .* xI + obj.b_sensor_i;
            end
        end

        function show_robot_path(obj, show)
            if(show==true)
                obj.sim.setInt32Signal('Path_draw',1);
            else
                obj.sim.setInt32Signal('Path_draw',0);
            end
        end

        % Gets robot dimension
        % W robot width
        % L robot lenght
        % H robot height
        function [W, L, H] = get_robot_dimension(obj)
            W = obj.W * 100;    %cm
            L = obj.L * 100;    %cm
            H = obj.H * 100;    %cm
        end

        function [output] = convert_pi_2pi(obj,input)
            [lin,col] = size(input);
            output = zeros(lin);
            for i=1:lin
                if input(i)<0
                    output(i) = input(i)+2*pi;
                else
                    output(i) = input(i);
                end
            end
        end

    end
end

