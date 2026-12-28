classdef simulator_interface < handle
%   simulator_interface CoppeliaSim connection interface for a Robot scene
%   The class provides the communication service and information
%   pre-processing for a MATLAB based control interface
%   Author: Luís Louro, luislouro@algoritmi.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt
% Copyright (C) 2025
%   2025/08/27
    
    properties (Access = private)
        client
        sim
        TargetHandle
    end
    
    properties
        TARGET_Number
        targetName
    end
    
    methods
        % Create a connection handler to a SAMU Simulation scene
        % remote_ip_address The remote IP address
        % remote_port The remote port
        function [obj,error] = simulator_interface()
            error = 0;
            obj.client = RemoteAPIClient();
            obj.sim = obj.client.require('sim');

            obj.TARGET_Number=2;
            
            % target handle
            for t=1:obj.TARGET_Number
                targetName{t} = ['/Target',num2str(t)];
                obj.TargetHandle{t}=obj.sim.getObject(targetName{t},'noError');
                if(obj.TargetHandle{t}==-1)
                    error=1;
                    disp('Error target not present');
                    return;
                end
            end

        end

        function start_simulation(obj)
            obj.sim.setStepping(true);
            obj.sim.startSimulation();
        end

        function step_simulation(obj)
            obj.sim.step();
        end
        
        function client = get_connection(obj)
            client = obj.client;
        end

        
        function [XTARGET,YTARGET] = get_TargetPosition( obj, t)
            tposition_cell = obj.sim.getObjectPosition(obj.TargetHandle{t});
        
            XTARGET=tposition_cell{1}*100;      %cm
            YTARGET=tposition_cell{2}*100;      %cm
        end
        
        function t = get_simulation_time(obj)
            t = obj.sim.getSimulationTime();
        end
        
        function sim_timestep = get_simulation_timestep(obj)
            sim_timestep = obj.sim.getFloatSignal('SimulationTimeStep');
        end
        
        function terminate(obj)
            obj.sim.stopSimulation();
        end
    end
    
end

