classdef SensorSuite < matlab.System
    %SENSORSUITE evtol.model.sampleSensors as a MATLAB System block: IMU, attitude estimate,
    %   navigation, air data and actuator telemetry, with the same noise models and rates.

    properties (Nontunable)
        Parameters = struct()
    end

    properties (Access = private)
        PreviousMeasurement
        StepIndex
    end

    methods (Access = protected)
        function resetImpl(obj)
            obj.PreviousMeasurement = [];
            obj.StepIndex = 0;
        end

        function [gyro, specificForce, quaternion, positionNed, velocityNed, velocityAirBody, ...
            rotorSpeed, surface, tilt] = ...
                stepImpl(obj, state, specificForceBody, windNed)
            measurement = evtol.model.sampleSensors(state, specificForceBody, windNed, ...
                obj.PreviousMeasurement, obj.StepIndex, obj.Parameters);
            obj.PreviousMeasurement = measurement;
            obj.StepIndex = obj.StepIndex + 1;

            gyro = measurement.gyro_radps;
            specificForce = measurement.specificForce_mps2;
            quaternion = measurement.quaternion;
            positionNed = measurement.positionNed_m;
            velocityNed = measurement.velocityNed_mps;
            velocityAirBody = measurement.velocityAirBody_mps;
            rotorSpeed = measurement.rotorSpeed_radps;
            surface = measurement.surface_rad;
            tilt = measurement.tilt_rad;
        end

        function [a, b, c] = isInputDirectFeedthroughImpl(~, ~, ~, ~)
            [a, b, c] = deal(true);
        end

        function sampleTime = getSampleTimeImpl(obj)
            sampleTime = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', ...
                obj.Parameters.derived.innerLoopStep_s);
        end

        function varargout = getOutputSizeImpl(obj)
            rotorCount = obj.Parameters.derived.rotorCount;
            varargout = {[3, 1], [3, 1], [4, 1], [3, 1], [3, 1], [3, 1], [1, rotorCount], ...
                [1, 3], [1, 1]};
        end

        function varargout = getOutputDataTypeImpl(~)
            varargout = repmat({'double'}, 1, 9);
        end

        function varargout = isOutputComplexImpl(~)
            varargout = repmat({false}, 1, 9);
        end

        function varargout = isOutputFixedSizeImpl(~)
            varargout = repmat({true}, 1, 9);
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
