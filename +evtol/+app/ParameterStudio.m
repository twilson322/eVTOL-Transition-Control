classdef ParameterStudio < handle
    %PARAMETERSTUDIO Window for editing every simulation parameter and flying the mission.
    %   evtol.app.ParameterStudio opens it. Each parameter group gets a tab with an editable table
    %   built from defaultParameters, so a new parameter appears here without touching this file.
    %   Angles stored in radians (fields ending _rad) are shown and edited in degrees. The loop
    %   rates and computation delay have their own fields because they are the settings most often
    %   swept. The trim corridor is recomputed only when a parameter group it depends on has
    %   changed.

    properties (Access = private)
        Figure
        TabGroup
        Tables = struct()
        InnerRateField
        OuterRateField
        DelayField
        StatusLabel
        Axes
        Parameters
        Corridor
        CorridorInputs
        RepositoryRoot
    end

    properties (Constant, Access = private)
        EditableGroups = {'environment', 'vehicle', 'wing', 'rotors', 'surfaces', 'tilt', ...
            'sensors', ...
            'control', 'mission', 'failure', 'simulation', 'trim'}
        CorridorGroups = {'vehicle', 'wing', 'rotors', 'surfaces', 'environment', 'trim'}
    end

    methods
        function app = ParameterStudio()
            app.RepositoryRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            app.Parameters = evtol.defaultParameters();
            app.buildWindow();
            app.showParameters(app.Parameters);
        end
    end

    methods (Access = private)
        function buildWindow(app)
            app.Figure = uifigure('Name', 'eVTOL Transition Studio', 'Position', ...
                [80, 80, 1500, 860]);
            root = uigridlayout(app.Figure, [1, 2], 'ColumnWidth', {620, '1x'});

            left = uigridlayout(root, [3, 1], 'RowHeight', {110, '1x', 40});
            rates = uigridlayout(left, [3, 2], 'ColumnWidth', {'1x', 140});
            uilabel(rates, 'Text', 'Inner loop rate (Hz): INDI, allocation, failure detection');
            app.InnerRateField = uieditfield(rates, 'numeric', 'Limits', [1, 10000], ...
                'LowerLimitInclusive', 'on');
            uilabel(rates, 'Text', 'Outer loop rate (Hz): position, velocity, attitude reference');
            app.OuterRateField = uieditfield(rates, 'numeric', 'Limits', [1, 10000], ...
                'LowerLimitInclusive', 'on');
            uilabel(rates, 'Text', 'Computation delay (inner-loop samples)');
            app.DelayField = uieditfield(rates, 'numeric', 'Limits', [0, 100], ...
                'RoundFractionalValues', 'on');

            app.TabGroup = uitabgroup(left);
            for group = app.EditableGroups
                tab = uitab(app.TabGroup, 'Title', group{1});
                layout = uigridlayout(tab, [1, 1]);
                app.Tables.(group{1}) = uitable(layout, 'ColumnName', ...
                    {'Parameter', 'Value', 'Unit'}, ...
                    'ColumnEditable', [false, true, false], 'ColumnWidth', {230, '1x', 90});
            end

            buttons = uigridlayout(left, [1, 4]);
            uibutton(buttons, 'Text', 'Fly mission', 'ButtonPushedFcn', @(~, ~) app.flyMission());
            uibutton(buttons, 'Text', 'Reset to defaults', 'ButtonPushedFcn', ...
                @(~, ~) app.resetToDefaults());
            uibutton(buttons, 'Text', 'Save parameters', 'ButtonPushedFcn', ...
                @(~, ~) app.saveParameters());
            uibutton(buttons, 'Text', 'Load parameters', 'ButtonPushedFcn', ...
                @(~, ~) app.loadParameters());

            right = uigridlayout(root, [3, 2], 'RowHeight', {'1x', '1x', 60});
            titles = {'Altitude above reference (m)', 'Airspeed (m/s) and tilt (deg)', ...
                'Pitch and angle of attack (deg)', 'Rotor thrust (N)'};
            app.Axes = gobjects(1, 4);
            for plotIndex = 1:4
                app.Axes(plotIndex) = uiaxes(right);
                title(app.Axes(plotIndex), titles{plotIndex});
                xlabel(app.Axes(plotIndex), 'Time (s)');
                grid(app.Axes(plotIndex), 'on');
            end
            app.StatusLabel = uilabel(right, 'Text', 'Edit parameters, then press Fly mission.', ...
                'WordWrap', 'on');
            app.StatusLabel.Layout.Column = [1, 2];
        end

        function showParameters(app, p)
            app.InnerRateField.Value = p.control.innerLoopRate_Hz;
            app.OuterRateField.Value = p.control.outerLoopRate_Hz;
            app.DelayField.Value = p.control.computationDelay_samples;
            for group = app.EditableGroups
                [names, values] = flattenStruct(p.(group{1}), '');
                rows = cell(numel(names), 3);
                for plotIndex = 1:numel(names)
                    [displayValue, unit] = toDisplay(names{plotIndex}, values{plotIndex});
                    rows(plotIndex, :) = {names{plotIndex}, displayValue, unit};
                end
                app.Tables.(group{1}).Data = rows;
            end
        end

        function p = readParameters(app)
            p = app.Parameters;
            for group = app.EditableGroups
                rows = app.Tables.(group{1}).Data;
                for plotIndex = 1:size(rows, 1)
                    name = rows{plotIndex, 1};
                    original = getNested(p.(group{1}), name);
                    p.(group{1}) = setNested(p.(group{1}), name, ...
                        fromDisplay(name, rows{plotIndex, 2}, original));
                end
            end
            p.control.innerLoopRate_Hz = app.InnerRateField.Value;
            p.control.outerLoopRate_Hz = app.OuterRateField.Value;
            p.control.computationDelay_samples = app.DelayField.Value;
        end

        function flyMission(app)
            try
                p = evtol.deriveParameters(app.readParameters());
            catch problem
                uialert(app.Figure, problem.message, 'Invalid parameters');
                return
            end
            progress = uiprogressdlg(app.Figure, 'Title', 'Flying', 'Indeterminate', 'on');
            cleanup = onCleanup(@() close(progress));
            corridorInputs = rmfield(p, setdiff(fieldnames(p), app.CorridorGroups));
            if isempty(app.Corridor) || ~isequal(corridorInputs, app.CorridorInputs)
                progress.Message = 'Recomputing the trim corridor for the changed vehicle...';
                app.Corridor = evtol.trim.computeTransitionCorridor(p);
                app.CorridorInputs = corridorInputs;
            end
            p = evtol.trim.attachSchedule(p, app.Corridor);
            progress.Message = sprintf('Simulating %.0f s at %g Hz inner / %g Hz outer...', ...
                p.derived.duration_s, p.control.innerLoopRate_Hz, p.control.outerLoopRate_Hz);
            result = evtol.sim.simulateMission(p, p);
            app.Parameters = p;
            app.plotResult(result);
        end

        function plotResult(app, result)
            log = result.log;
            time = log.time_s;
            cla(app.Axes(1));
            plot(app.Axes(1), time, log.positionReferenceNed_m(:, 3) - log.positionNed_m(:, 3));

            cla(app.Axes(2));
            plot(app.Axes(2), time, log.airspeed_mps, time, rad2deg(log.tilt_rad));
            legend(app.Axes(2), {'airspeed (m/s)', 'tilt (deg)'}, 'Location', 'best');

            cla(app.Axes(3));
            plot(app.Axes(3), time, rad2deg(log.euler_rad(:, 2)), time, ...
                rad2deg(log.angleOfAttack_rad));
            legend(app.Axes(3), {'pitch (deg)', 'angle of attack (deg)'}, 'Location', 'best');

            cla(app.Axes(4));
            plot(app.Axes(4), time, log.thrust_N);
            legend(app.Axes(4), compose('rotor %d', 1:size(log.thrust_N, 2)), 'Location', 'best');

            metrics = result.metrics;
            app.StatusLabel.Text = ...
                sprintf(['Crashed: %d | Max altitude deviation %.2f m | Max horizontal ' ...
                'error %.2f m | ', ...
                'Max angle of attack %.1f deg | Final position error %.2f m'], result.crashed, ...
                metrics.maximumAltitudeDeviation_m, metrics.maximumHorizontalError_m, ...
                    rad2deg(metrics.maximumAngleOfAttack_rad), metrics.finalPositionError_m);
        end

        function resetToDefaults(app)
            app.Parameters = evtol.defaultParameters();
            app.showParameters(app.Parameters);
        end

        function saveParameters(app)
            [file, folder] = uiputfile('*.mat', 'Save parameters', ...
                fullfile(app.RepositoryRoot, 'parameters.mat'));
            if isequal(file, 0); return; end
            parameters = app.readParameters(); %#ok<NASGU>
            save(fullfile(folder, file), 'parameters');
        end

        function loadParameters(app)
            [file, folder] = uigetfile('*.mat', 'Load parameters', app.RepositoryRoot);
            if isequal(file, 0); return; end
            loaded = load(fullfile(folder, file), 'parameters');
            app.Parameters = loaded.parameters;
            app.showParameters(app.Parameters);
        end
    end
end

function [names, values] = flattenStruct(structure, prefix)
names = {};
values = {};
for field = fieldnames(structure)'
    name = [prefix, field{1}];
    value = structure.(field{1});
    if isstruct(value) && isscalar(value)
        [childNames, childValues] = flattenStruct(value, [name, '.']);
        names = [names, childNames]; %#ok<AGROW>
        values = [values, childValues]; %#ok<AGROW>
    else
        names{end + 1} = name; %#ok<AGROW>
        values{end + 1} = value; %#ok<AGROW>
    end
end
end

function value = getNested(structure, dottedName)
path = strsplit(dottedName, '.');
value = getfield(structure, path{:}); %#ok<GFLD>
end

function structure = setNested(structure, dottedName, value)
path = strsplit(dottedName, '.');
structure = setfield(structure, path{:}, value); %#ok<SFLD>
end

function [text, unit] = toDisplay(name, value)
unit = unitFromName(name);
if ischar(value)
    text = value;
elseif endsWith(name, '_rad')
    text = mat2str(rad2deg(value), 6);
else
    text = mat2str(value, 6);
end
end

function value = fromDisplay(name, text, original)
if ischar(original)
    value = strtrim(text);
    return
end
numbers = parseMatrix(text);
if endsWith(name, '_rad')
    numbers = deg2rad(numbers);
end
if islogical(original)
    value = logical(numbers);
else
    value = numbers;
end
end

function matrix = parseMatrix(text)
%Reads '[1 2; 3 4]', '1e-3', 'Inf' or '[true false]' without evaluating code.
text = regexprep(strtrim(text), '^\[|\]$', '');
text = regexprep(text, '\<true\>', '1');
text = regexprep(text, '\<false\>', '0');
rows = strsplit(text, ';');
matrix = [];
for rowIndex = 1:numel(rows)
    row = sscanf(strrep(rows{rowIndex}, ',', ' '), '%f')';
    if rowIndex > 1 && numel(row) ~= size(matrix, 2)
        error('evtol:badMatrix', 'Rows of "%s" have different lengths.', text);
    end
    matrix = [matrix; row]; %#ok<AGROW>
end
end

function unit = unitFromName(name)
suffixes = {'kg', 'm', 'm2', 'mps', 'mps2', 'kgm2', 'kgpm3', 'rad', 'radps', 's', 'Hz', 'Pa', ...
    'N', ...
    'Npradps2', 'Nprad', 'samples', 'pmps', '1ps', '1ps2', '1ps3', 'meterSeconds', ...
        'radpspsqrtHz', 'mps2psqrtHz', 'deg'};
labels = {'kg', 'm', 'm^2', 'm/s', 'm/s^2', 'kg m^2', 'kg/m^3', 'deg', 'rad/s', 's', 'Hz', 'Pa', ...
    'N', ...
    'N/(rad/s)^2', 'N s/rad', 'samples', '1/(m/s)', '1/s', '1/s^2', '1/s^3', 'm s', ...
        'rad/s/sqrt(Hz)', 'm/s^2/sqrt(Hz)', 'deg'};
unitBySuffix = containers.Map(suffixes, labels);
tokens = regexp(name, '_([A-Za-z0-9]+)$', 'tokens', 'once');
if ~isempty(tokens) && isKey(unitBySuffix, tokens{1})
    unit = unitBySuffix(tokens{1});
else
    unit = '-';
end
end
