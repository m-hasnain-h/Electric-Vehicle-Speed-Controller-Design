function speed = run_bldc
% Run the R2026b PID model and export its logged rotor speed to work/.

root = fileparts(fileparts(mfilename('fullpath')));
modelFolder = fullfile(root, 'models', 'bldc');
work = fullfile(root, 'work');
if ~isfolder(work)
    mkdir(work);
end
originalFolder = pwd;
restoreFolder = onCleanup(@() cd(originalFolder)); %#ok<NASGU>

model = 'BLDC_simscape';
modelFile = fullfile(modelFolder, [model '.slx']);
if bdIsLoaded(model)
    assert(strcmp(get_param(model, 'FileName'), modelFile), ...
        'Close the other BLDC_simscape model before running this copy.');
else
    load_system(modelFile);
    closeModel = onCleanup(@() close_system(model, 0)); %#ok<NASGU>
end
originalPath = path;
addpath(modelFolder);
restorePath = onCleanup(@() path(originalPath)); %#ok<NASGU>
cd(work);

input = Simulink.SimulationInput(model);
input = input.setModelParameter('SignalLogging', 'on');
output = sim(input);
trace = output.logsout.getElement('rotor_speed_rad_per_s').Values;
speed = table(trace.Time(:), trace.Data(:), ...
    'VariableNames', {'time_s', 'rotor_speed_rad_per_s'});
assert(~isempty(speed) && all(isfinite(speed.rotor_speed_rad_per_s)), ...
    'The simulation did not produce a finite rotor-speed trace.');
csvFile = fullfile(work, 'pid-rotor-speed.csv');
writetable(speed, csvFile);
fprintf('Logged %.3f s of rotor speed to %s\n', speed.time_s(end), csvFile);
end
