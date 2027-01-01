function build_vehicle_spike_model
% Rebuild the driving demo from the team's original EV Simscape model.
root = fileparts(fileparts(mfilename('fullpath')));
work = fullfile(root, 'work', 'vehicle');
if ~isfolder(work)
    mkdir(work);
end
diary(fullfile(work, 'build.log'));
cleanupLog = onCleanup(@() diary('off')); %#ok<NASGU>
assert(~bdIsLoaded('vehicle_spike_control'), 'Close vehicle_spike_control before rebuilding.');
source = fullfile(root, 'models', 'vehicle', 'ev.slx');
destination = fullfile(work, 'vehicle_spike_control.slx');
copyfile(source, destination, 'f');
[~, model] = fileparts(destination);
load_system(destination);
cleanupModel = onCleanup(@() close_system(model, 0)); %#ok<NASGU>

legacy = {'Battery1','Bus Selector','Controlled Current Source','powergui', ...
    'Longitudinal Driver1','Constant','Signal Builder','Gain','Display','Display1', ...
    'Display2','Display3','Display4','Scope','Scope1','Scope2','Scope3','Scope4', ...
    'Scope5','Scope6','Constant1','Integrator','Product'};
for k = 1:numel(legacy)
    delete_block([model '/' legacy{k}]);
end
% The archived gear reverses the vehicle under positive throttle.
set_param([model '/Simple Gear'],'rotation_direction','1');
blocks = find_system(model,'SearchDepth',1,'Type','Block');
for k = 1:numel(blocks)
    block = blocks{k};
    if startsWith(get_param(block,'Name'),'Simulink-PS')
        % Filter sampled commands and provide derivatives to Simscape.
        set_param(block,'Unit','V','FilteringAndDerivatives','filter');
    end
end

% Same driving cycle and spikes for both arms of the experiment.
dt = 0.02;
t = (0:dt:54)';
clean = interp1([0 3 12 20 28 36 45 54], [0 0 12 12 19 19 10 10], t);
random = RandStream('mt19937ar','Seed',5415);
spikeTimes = [7 14 17 23 26 31 34 39 43 48] + 0.5*rand(random,1,10);
spikeMagnitudes = [1 -1 1 -1 1 1 -1 1 -1 1].*(12 + 12*rand(random,1,10));
raw = clean;
for k = 1:numel(spikeTimes)
    pulse = t >= spikeTimes(k) & t < spikeTimes(k)+0.10;
    raw(pulse) = raw(pulse)+spikeMagnitudes(k);
end
ws = get_param(model,'ModelWorkspace');
assignin(ws,'cleanSpeedCommand',[t clean]);
assignin(ws,'rawSpeedCommand',[t raw]);
add_block('simulink/Sources/From Workspace',[model '/Requested speed with spikes'], ...
    'VariableName','rawSpeedCommand','SampleTime','0.02','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'Position',[-405 -100 -235 -65]);
add_block('simulink/Sources/From Workspace',[model '/Clean scenario target'], ...
    'VariableName','cleanSpeedCommand','SampleTime','0.02','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'Position',[-405 -170 -235 -135]);
add_block('simulink/Sources/Constant',[model '/Spike protection'], ...
    'Value','1','SampleTime','0.02','Position',[-405 0 -235 32]);
add_block('simulink/Discrete/Zero-Order Hold',[model '/Sample vehicle speed'], ...
    'SampleTime','0.02','Position',[-260 116 -200 154]);
add_block('simulink/Discrete/Unit Delay',[model '/Feedback sample delay'], ...
    'SampleTime','0.02','InitialCondition','0','Position',[-190 116 -148 154]);
driver = [model '/Longitudinal PI driver'];
add_block('simulink/User-Defined Functions/MATLAB Function',driver, ...
    'Position',[-135 -108 63 45]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',driver);
chart.Script = fileread(fullfile(root,'tools','vehicle_driver_source.txt'));

outConverter = find_system(model,'SearchDepth',1,'RegExp','on','Name','^PS-Simulink\s+Converter$');
inputConverter = find_system(model,'SearchDepth',1,'RegExp','on','Name','^Simulink-PS\s+Converter$');
brakeConverter = find_system(model,'SearchDepth',1,'RegExp','on','Name','^Simulink-PS\s+Converter1$');
add_line(model,'Requested speed with spikes/1','Longitudinal PI driver/1','autorouting','on');
add_line(model,'Sample vehicle speed/1','Feedback sample delay/1','autorouting','on');
add_line(model,'Feedback sample delay/1','Longitudinal PI driver/2','autorouting','on');
add_line(model,'Spike protection/1','Longitudinal PI driver/3','autorouting','on');
out = get_param(outConverter{1},'PortHandles');
sample = get_param([model '/Sample vehicle speed'],'PortHandles');
add_line(model,out.Outport(1),sample.Inport(1),'autorouting','on');
driverPorts = get_param(driver,'PortHandles');
inputs = get_param(inputConverter{1},'PortHandles');
staleLine = get_param(inputs.Inport(1),'Line');
if staleLine ~= -1
    delete_line(staleLine);
end
add_line(model,driverPorts.Outport(1),inputs.Inport(1),'autorouting','on');
inputs = get_param(brakeConverter{1},'PortHandles');
staleLine = get_param(inputs.Inport(1),'Line');
if staleLine ~= -1
    delete_line(staleLine);
end
add_line(model,driverPorts.Outport(2),inputs.Inport(1),'autorouting','on');

add_block('simulink/Signal Routing/Mux',[model '/Speed traces'], ...
    'Inputs','3','Position',[120 -170 128 -90]);
add_block('simulink/Sinks/Scope',[model '/Command and vehicle speed (km per h)'], ...
    'Position',[180 -155 225 -108]);
add_line(model,'Requested speed with spikes/1','Speed traces/1','autorouting','on');
add_line(model,'Longitudinal PI driver/3','Speed traces/2','autorouting','on');
add_line(model,'Sample vehicle speed/1','Speed traces/3','autorouting','on');
add_line(model,'Speed traces/1','Command and vehicle speed (km per h)/1','autorouting','on');
for k = 1:4
    names = {'Clean scenario target','Requested speed with spikes','Longitudinal PI driver','Sample vehicle speed'};
    signals = {'target_kph','raw_kph','conditioned_kph','vehicle_kph'};
    ports = get_param([model '/' names{k}],'PortHandles');
    index = 1;
    if k == 3
        index = 3;
    end
    if k == 1
        add_block('simulink/Sinks/Terminator',[model '/Target logging'], ...
            'Position',[-160 -162 -140 -142]);
        add_line(model,'Clean scenario target/1','Target logging/1');
    end
    set_param(ports.Outport(index),'DataLogging','on', ...
        'DataLoggingNameMode','Custom','DataLoggingName',signals{k});
end
set_param(model,'Solver','ode23t','MaxStep','0.02','StopTime','54', ...
    'SignalLogging','on','ReturnWorkspaceOutputs','on','StopFcn','');
save_system(model,destination);
fprintf('Saved %s\n',destination);
end
