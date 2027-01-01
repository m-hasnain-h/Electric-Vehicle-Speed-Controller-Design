function results = run_vehicle_spike_test
% Compare the same driving cycle with command protection on and off.
root = fileparts(fileparts(mfilename('fullpath')));
work = fullfile(root,'work','vehicle');
if ~isfolder(work)
    mkdir(work);
end
file = fullfile(root,'models','vehicle','vehicle_spike_control.slx');
if ~isfile(file)
    file = fullfile(work,'vehicle_spike_control.slx');
end
diary(fullfile(work,'validation.log'));
finishLog = onCleanup(@() diary('off')); %#ok<NASGU>
here = pwd;
cd(work);
restoreDir = onCleanup(@() cd(here)); %#ok<NASGU>
model = 'vehicle_spike_control';
assert(~bdIsLoaded(model),'Close vehicle_spike_control before running the benchmark.');
load_system(file);
closeModel = onCleanup(@() close_system(model,0)); %#ok<NASGU>

for enabled = [1 0]
    input = Simulink.SimulationInput(model);
    input = input.setBlockParameter([model '/Spike protection'],'Value',num2str(enabled));
    output = sim(input);
    logs = output.logsout;
    speed = logs.get('vehicle_kph').Values;
    clean = logs.get('target_kph').Values;
    raw = logs.get('raw_kph').Values;
    conditioned = logs.get('conditioned_kph').Values;
    t = speed.Time(:);
    assert(abs(t(end)-54) < 1e-6 && all(isfinite(speed.Data(:))), ...
        'The model must complete its drive cycle with finite speed.');
    assert(min(speed.Data(:)) > -0.5 && max(speed.Data(:)) > 5, ...
        'Positive drive commands must move the vehicle forward.');
    data = table(t, sample(clean,t), sample(raw,t), sample(conditioned,t), speed.Data(:), ...
        'VariableNames',{'time_s','target_kph','raw_kph','conditioned_kph','vehicle_kph'});
    if enabled
        results.protected = data;
        writetable(data,fullfile(work,'protected.csv'));
    else
        results.unprotected = data;
        writetable(data,fullfile(work,'unprotected.csv'));
    end
    fprintf('Protection %d: vehicle speed RMSE %.3f km/h, peak %.3f km/h\n', ...
        enabled,sqrt(mean((data.vehicle_kph-data.target_kph).^2)),max(data.vehicle_kph));
end
end

function values = sample(signal,t)
values = interp1(signal.Time(:),signal.Data(:),t,'previous','extrap');
end
