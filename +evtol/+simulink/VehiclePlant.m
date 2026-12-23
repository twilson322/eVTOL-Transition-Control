classdef VehiclePlant < matlab.System
    %VEHICLEPLANT The 6-DOF plant of evtol.model as a MATLAB System block.
    %   Outputs depend only on the current state (no direct feedthrough), so the block closes a
    %   feedback loop without an algebraic loop. Each step mirrors evtol.sim.simulateMission:
    %   integrate with the applied command, apply the configured rotor failure once its onset time
    %   is reached, then draw the turbulence seen at the next step. Requires R2020a or newer.

    properties (Nontunable)
        Parameters = struct()
    end

    properties (Access = private)
        PlantParameters
        State
        AppliedCommand
        GustNed
        WindNed
        StepIndex
        FailureApplied
    end

    methods (Access = protected)
        function resetImpl(obj)
            Parameters = obj.Parameters;
            rng(Parameters.sensors.randomSeed);
            Parameters.activeFailure.rotorStopped = false(1, Parameters.derived.rotorCount);
            Parameters.activeFailure.rotorStuck = false(1, Parameters.derived.rotorCount);
            obj.PlantParameters = Parameters;
            obj.FailureApplied = false;
            obj.StepIndex = 0;

            index = Parameters.derived.stateIndex;
            obj.State = evtol.sim.initialHoverState(Parameters);
            obj.AppliedCommand = struct('rotorSpeed_radps', obj.State(index.rotorSpeed)', ...
                'surface_rad', obj.State(index.surface)', 'tilt_rad', obj.State(index.tilt));
            obj.GustNed = zeros(3, 1);
            obj.applyFailureIfDue();
            obj.advanceTurbulence();
        end

        function [state, specificForceBody, windNed] = outputImpl(obj, ~, ~, ~)
            state = obj.State;
            [~, specificForceBody] = evtol.model.stateDerivative(obj.State, obj.AppliedCommand, ...
                obj.WindNed, obj.PlantParameters);
            windNed = obj.WindNed;
        end

        function updateImpl(obj, rotorSpeedCommand, surfaceCommand, tiltCommand)
            PlantParameters = obj.PlantParameters;
            obj.AppliedCommand = struct('rotorSpeed_radps', rotorSpeedCommand(:)', ...
                'surface_rad', surfaceCommand(:)', 'tilt_rad', tiltCommand);
            substeps = PlantParameters.simulation.plantSubsteps;
            for substep = 1:substeps
                obj.State = evtol.model.rungeKutta4Step(obj.State, obj.AppliedCommand, ...
                    obj.WindNed, PlantParameters, ...
                    PlantParameters.derived.innerLoopStep_s / substeps);
            end
            obj.StepIndex = obj.StepIndex + 1;
            obj.applyFailureIfDue();
            obj.advanceTurbulence();
        end

        function flag = isInputDirectFeedthroughImpl(~, ~, ~, ~)
            flag = false;
        end

        function sampleTime = getSampleTimeImpl(obj)
            sampleTime = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', ...
                obj.Parameters.derived.innerLoopStep_s);
        end

        function [stateSize, forceSize, windSize] = getOutputSizeImpl(obj)
            stateSize = [obj.Parameters.derived.stateCount, 1];
            forceSize = [3, 1];
            windSize = [3, 1];
        end

        function [a, b, c] = getOutputDataTypeImpl(~)
            [a, b, c] = deal('double');
        end

        function [a, b, c] = isOutputComplexImpl(~)
            [a, b, c] = deal(false);
        end

        function [a, b, c] = isOutputFixedSizeImpl(~)
            [a, b, c] = deal(true);
        end
    end

    methods (Access = private)
        function applyFailureIfDue(obj)
            PlantParameters = obj.PlantParameters;
            time = obj.StepIndex * PlantParameters.derived.innerLoopStep_s;
            if ~obj.FailureApplied && PlantParameters.failure.rotorIndex > 0 && ...
                time >= PlantParameters.failure.onsetTime_s
                obj.PlantParameters = evtol.sim.applyFailure(PlantParameters);
                obj.FailureApplied = true;
            end
        end

        function advanceTurbulence(obj)
            PlantParameters = obj.PlantParameters;
            index = PlantParameters.derived.stateIndex;
            previousWind = PlantParameters.environment.meanWindNed_mps + obj.GustNed;
            airspeed = norm(obj.State(index.velocity) - previousWind);
            obj.GustNed = evtol.model.updateTurbulence(obj.GustNed, airspeed, ...
                PlantParameters.derived.innerLoopStep_s, PlantParameters);
            obj.WindNed = PlantParameters.environment.meanWindNed_mps + obj.GustNed;
        end
    end

    methods (Static, Access = protected)
        function simulateUsing = getSimulateUsingImpl
            simulateUsing = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end
