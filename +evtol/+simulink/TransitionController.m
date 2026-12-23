classdef TransitionController < matlab.System
    %TRANSITIONCONTROLLER evtol.control.controllerStep as a MATLAB System block: INDI inner loop,
    %   outer loop, constrained allocation, failure detection and contingency guidance. It runs at
    %   Parameters.control.innerLoopRate_Hz and runs its own outer loop at outerLoopRate_Hz, so
    %   both loop rates are set from the parameter struct, not from the diagram.

    properties (Nontunable)
        Parameters = struct()
        ReferenceFunctionName = 'evtol.guidance.missionReference'
    end

    properties (Access = private)
        ControllerState
    end

    methods (Access = protected)
        function resetImpl(obj)
            obj.ControllerState = [];
        end

        function [rotorSpeedCommand, surfaceCommand, tiltCommand, ...
            detectedFailure] = stepImpl(obj, ...
                gyro, specificForce, quaternion, positionNed, velocityNed, velocityAirBody, ...
                    rotorSpeed, surface, tilt, time)
            Parameters = obj.Parameters;
            measurement = struct('gyro_radps', gyro, 'specificForce_mps2', specificForce, ...
                'quaternion', quaternion, ...
                'positionNed_m', positionNed, 'velocityNed_mps', velocityNed, ...
                    'velocityAirBody_mps', velocityAirBody, ...
                'rotorSpeed_radps', rotorSpeed(:)', 'surface_rad', surface(:)', 'tilt_rad', tilt);
            if isempty(obj.ControllerState)
                initialThrust = evtol.model.rotorThrust(measurement.rotorSpeed_radps, ...
                    zeros(1, Parameters.derived.rotorCount), Parameters);
                obj.ControllerState = evtol.control.initializeController(measurement, ...
                    [initialThrust, measurement.surface_rad], Parameters);
            end
            reference = feval(obj.ReferenceFunctionName, time, Parameters);
            [obj.ControllerState, appliedCommand] = ...
                evtol.control.controllerStep(obj.ControllerState, measurement, reference, ...
                Parameters, time);

            rotorSpeedCommand = appliedCommand.rotorSpeed_radps;
            surfaceCommand = appliedCommand.surface_rad;
            tiltCommand = appliedCommand.tilt_rad;
            detectedFailure = double(obj.ControllerState.detectedFailure);
        end

        function varargout = isInputDirectFeedthroughImpl(~, varargin)
            varargout = repmat({true}, 1, numel(varargin));
        end

        function sampleTime = getSampleTimeImpl(obj)
            sampleTime = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', ...
                obj.Parameters.derived.innerLoopStep_s);
        end

        function [rotorSize, surfaceSize, tiltSize, failureSize] = getOutputSizeImpl(obj)
            rotorCount = obj.Parameters.derived.rotorCount;
            rotorSize = [1, rotorCount];
            surfaceSize = [1, 3];
            tiltSize = [1, 1];
            failureSize = [1, rotorCount];
        end

        function varargout = getOutputDataTypeImpl(~)
            varargout = repmat({'double'}, 1, 4);
        end

        function varargout = isOutputComplexImpl(~)
            varargout = repmat({false}, 1, 4);
        end

        function varargout = isOutputFixedSizeImpl(~)
            varargout = repmat({true}, 1, 4);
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
