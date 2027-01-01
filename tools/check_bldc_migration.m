function check_bldc_migration(runFolder)
% Convert a copy of the legacy model and try a short R2026b simulation.

root = fileparts(fileparts(mfilename('fullpath')));
work = fullfile(root, 'work');
if ~isfolder(work)
    mkdir(work);
end
resume = nargin > 0;
if ~resume
    runFolder = tempname(work);
    mkdir(runFolder);
end
diary(fullfile(runFolder, 'validation.log'));
finishLog = onCleanup(@() diary('off')); %#ok<NASGU>
originalFolder = pwd;
restoreFolder = onCleanup(@() cd(originalFolder)); %#ok<NASGU>
fprintf('MATLAB %s\nWorking directory: %s\n', version, runFolder);

sourceFolder = fullfile(root, 'models', 'bldc');
files = {'BLDC.slx', 'speed.fis', 'regulator.fis'};
if ~resume
    for k = 1:numel(files)
        copyfile(fullfile(sourceFolder, files{k}), runFolder);
    end
end
cd(runFolder);
fprintf('Simulink: %s\nFuzzy Logic Toolbox: %s\nConverter: %s\n', ...
    which('load_system'), which('readfis'), which('spsConversionAssistant'));

try
    readfis('speed.fis');
    readfis('regulator.fis');
    fprintf('Both FIS files parsed successfully.\n');
    if ~resume
        legacyFile = fullfile(runFolder, 'BLDC.slx');
        spsConversionAssistant(legacyFile, runFolder);
        fprintf('Conversion assistant returned.\n');
    end

    migratedFile = fullfile(runFolder, 'BLDC_simscape.slx');
    load_system(migratedFile);
    migratedModel = 'BLDC_simscape';
    blocks = find_system(migratedModel, 'SearchDepth', 1, 'Type', 'Block');
    expectedRules = {'speed.fis', 'regulator.fis'};
    updatedRules = {};
    for k = 1:numel(blocks)
        params = get_param(blocks{k}, 'ObjectParameters');
        if isfield(params, 'FIS')
            previousRule = get_param(blocks{k}, 'FIS');
            for rule = expectedRules
                if contains(previousRule, rule{1})
                    set_param(blocks{k}, 'FIS', ['''' rule{1} '''']);
                    updatedRules{end+1} = rule{1}; %#ok<AGROW>
                end
            end
        end
    end
    assert(all(ismember(expectedRules, updatedRules)), ...
        'Could not locate both original fuzzy-rule references.');
    % The experimental controlled source has no electrical connections.
    set_param([migratedModel '/Controlled Voltage Source'], 'Commented', 'on');
    % Delay each inverter gate by one major time step to break the
    % direct-feedthrough loop introduced by the migrated Simscape plant.
    driver = [migratedModel '/PWM Driver'];
    inverter = [migratedModel '/PWM Inverter'];
    driverPorts = get_param(driver, 'PortHandles');
    driverPosition = get_param(driver, 'Position');
    inverterPosition = get_param(inverter, 'Position');
    for gate = 1:6
        delay = sprintf('%s/Gate Memory %d', migratedModel, gate);
        if getSimulinkBlockHandle(delay) < 0
            [~, delayName] = fileparts(delay);
            delete_line(migratedModel, sprintf('PWM Driver/%d', gate), ...
                sprintf('PWM Inverter/%d', gate));
            x = round((driverPosition(3) + inverterPosition(1)) / 2);
            y = driverPosition(2) + 24 * (gate - 1);
            add_block('simulink/Discrete/Memory', delay, ...
                'Position', [x-15 y x+15 y+18], 'InitialCondition', '0');
            delayPorts = get_param(delay, 'PortHandles');
            add_line(migratedModel, driverPorts.Outport(gate), ...
                delayPorts.Inport(1), 'autorouting', 'on');
            add_line(migratedModel, [delayName '/1'], ...
                sprintf('PWM Inverter/%d', gate), 'autorouting', 'on');
        end
    end
    save_system(migratedModel);
    fprintf('Migrated model saved with local FIS references and gate memory.\n');

    scopePorts = get_param([migratedModel '/Scope2'], 'PortHandles');
    speedLine = get_param(scopePorts.Inport(1), 'Line');
    speedPort = get_param(speedLine, 'SrcPortHandle');
    set_param(speedPort, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', ...
        'DataLoggingName', 'rotor_speed_rad_per_s');
    save_system(migratedModel);
    simIn = Simulink.SimulationInput(migratedModel);
    simIn = simIn.setModelParameter('StopTime', '0.25');
    simIn = simIn.setModelParameter('SignalLogging', 'on');
    output = sim(simIn);
    speed = output.logsout.getElement('rotor_speed_rad_per_s').Values;
    assert(~isempty(speed.Time) && all(isfinite(speed.Data(:))), ...
        'Simulation did not return a finite rotor-speed trace.');
    writetable(table(speed.Time(:), speed.Data(:), ...
        'VariableNames', {'time_s', 'rotor_speed_rad_per_s'}), ...
        fullfile(runFolder, 'rotor-speed.csv'));
    fprintf('R2026b smoke simulation passed for 0.25 s. Final rotor speed: %.3f rad/s.\n', ...
        speed.Data(end));
catch exception
    fprintf(2, '%s\n', getReport(exception, 'extended', 'hyperlinks', 'off'));
end
fprintf('Validation finished.\n');
end
