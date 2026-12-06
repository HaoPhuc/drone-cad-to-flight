function tidyModel()
% TIDYMODEL  Reorganise fixYawControl into readable subsystems.
%
%   In MATLAB, from the project folder:   addpath tools; tidyModel
%
% Groups the ~90 loose top-level blocks by job and auto-arranges every
% level. Top level afterwards (signals flow left to right):
%
%   keyboard commands  ->  Targets  ->  Position control  ->  Attitude control
%   (fly.m writes these)                                     Yaw control      -> Mixer -> Plant
%                                                            Altitude control
%                         measurements (x, y, z, rotX, rotY, rotZ, wz) come back from Plant
%
% Only blocks move; no gain, connection or setting changes. The command
% blocks fly.m writes (v_fwd_cmd, v_right_cmd, vz_cmd, yaw_rate_cmd,
% pitch_ref, roll_ref) stay on the top level. The model is saved only if
% every flighttest check still passes. Log: logs/tidy_log.txt.

mdl = 'fixYawControl';
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'models')); addpath(fullfile(root, 'tools'));
Simulink.fileGenControl('set', 'CacheFolder', fullfile(root, 'build'), ...
    'CodeGenFolder', fullfile(root, 'build'), 'createDir', true);
if ~exist(fullfile(root, 'logs'), 'dir'), mkdir(fullfile(root, 'logs')); end
logFile = fullfile(root, 'logs', 'tidy_log.txt');
if exist(logFile, 'file'), delete(logFile); end
diary(logFile); dOff = onCleanup(@() diary('off')); %#ok<NASGU>

try
    if bdIsLoaded(mdl) && strcmp(get_param(mdl, 'Dirty'), 'on')
        error('tidy:dirty', 'Model has unsaved changes: close it without saving first.');
    end
    load_system(mdl);
    alreadyGrouped = getSimulinkBlockHandle([mdl '/Plant']) ~= -1;
    if ~alreadyGrouped

    commands = {'v_fwd_cmd', 'v_right_cmd', 'vz_cmd', 'yaw_rate_cmd', 'pitch_ref', 'roll_ref'};
    groups = {
        'Targets', {'bodyToWorld', 'vx_slew', 'vy_slew', 'x_ref', 'y_ref', 'ax_ff', 'ay_ff', ...
                    'yaw_rate_slew', 'yaw_ref', 'yaw_rate_ff', 'vz_slew', 'z_ref', 'az_ff', ...
                    'az_ff_gain', 'vz_ff_gain'}
        'Position control', {'sum_xerr', 'sum_yerr', 'PIDx', 'PIDy', 'sum_ax', 'sum_ay', ...
                    'posToTilt', 'sum_pitchref', 'sum_rollref'}
        'Attitude control', {'Minus1', 'Minus2', 'PID Controller1', 'PID Controller2'}
        'Yaw control', {'Minus3', 'yaw_err_wrap', 'PID Controller3', 'Gain', 'Sum'}
        'Altitude control', {'PID Controller (2DOF)', 'Constant', 'Sum1'}
        'Mixer', {'MATLAB Function1', 'Gain1', 'Gain2', 'Gain3', 'Gain4', ...
                    'rpm_sat1', 'rpm_sat2', 'rpm_sat3', 'rpm_sat4'}};

    % everything else (Simscape body, joint, props, converters, sensors) = Plant
    allBlk = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');
    allBlk = allBlk(~strcmp(allBlk, mdl));
    used = [commands, groups{:, 2}];
    names = get_param(allBlk, 'Name');
    plantPaths = allBlk(~ismember(names, used));
    plantH = cell2mat(get_param(plantPaths, 'Handle'));

    for g = 1:size(groups, 1)
        h = zeros(1, numel(groups{g, 2}));
        for k = 1:numel(groups{g, 2})
            h(k) = getSimulinkBlockHandle([mdl '/' groups{g, 2}{k}]);
            if h(k) == -1, error('tidy:block', 'Block not found: %s', groups{g, 2}{k}); end
        end
        makeSubsystem(mdl, h, groups{g, 1});
    end
    makeSubsystem(mdl, plantH', 'Plant');
    end   % ~alreadyGrouped
    subs = {'Targets', 'Position control', 'Attitude control', 'Yaw control', ...
        'Altitude control', 'Mixer', 'Plant'};

    removeDanglingConnPorts([mdl '/Plant']);

    % name the subsystem ports after the signals they carry
    % (outports first, so inports fed by another subsystem can copy them)
    for k = 1:numel(subs), nameOutports([mdl '/' subs{k}]); end
    for k = 1:numel(subs), nameInports([mdl '/' subs{k}]); end

    for k = 1:numel(subs)
        Simulink.BlockDiagram.arrangeSystem([mdl '/' subs{k}]);
    end
    layoutTop(mdl);
    addNote(mdl);

    fprintf('\nSubsystems made and arranged. Running the flight checks...\n');
    ok = flighttest([], mdl);
    if ok
        save_system(mdl);
        fprintf('\nMODEL SAVED (tidied).\nTIDY_DONE_OK\n');
    else
        fprintf('\nA check failed: model NOT saved. Close it without saving.\nTIDY_DONE_FAIL\n');
    end
catch ME
    fprintf(2, '%s\n', getReport(ME, 'extended', 'hyperlinks', 'off'));
    fprintf('TIDY_DONE_ERROR\n');
end
end

% ---------------------------------------------------------------------
function makeSubsystem(mdl, h, name)
before = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
Simulink.BlockDiagram.createSubsystem(h);
after = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
newSub = setdiff(after, before);
set_param(newSub{1}, 'Name', name);
fprintf('  made subsystem "%s" (%d blocks)\n', name, numel(h));
end

function removeDanglingConnPorts(plant)
% createSubsystem exposed the propellers' unused airflow ports (Va/Vv) as
% Conn ports on the Plant block. They were unconnected before; remove them.
pm = find_system(plant, 'SearchDepth', 1, 'BlockType', 'PMIOPort');
for k = 1:numel(pm)
    ph = get_param(pm{k}, 'PortHandles');
    ports = [ph.LConn, ph.RConn];
    for p = ports
        ln = get_param(p, 'Line');
        if ln ~= -1, delete_line(ln); end
    end
    delete_block(pm{k});
end
if ~isempty(pm), fprintf('  removed %d unused Conn ports from Plant\n', numel(pm)); end
end

function nameOutports(sub)
nice = containers.Map( ...
    {'x_ref', 'y_ref', 'z_ref', 'yaw_ref', 'ax_ff', 'ay_ff', 'yaw_rate_ff', ...
     'az_ff_gain', 'vz_ff_gain', 'sum_pitchref', 'sum_rollref', 'PID Controller1', ...
     'PID Controller2', 'Sum', 'Sum1', 'rpm_sat1', 'rpm_sat2', 'rpm_sat3', 'rpm_sat4', ...
     'px_conv', 'py_conv', 'PS-Simulink Converter', 'PS-Simulink Converter1'}, ...
    {'x target', 'y target', 'z target', 'heading target', 'ax feedforward', ...
     'ay feedforward', 'turn rate feedforward', 'climb accel feedforward', ...
     'climb rate feedforward', 'rotX target', 'rotY target', 'u_roll', 'u_pitch', ...
     'u_yaw', 'rpm_col', 'motor 1 FL', 'motor 2 FR', 'motor 3 BL', 'motor 4 BR', ...
     'x', 'y', 'z', 'wz'});
outs = find_system(sub, 'SearchDepth', 1, 'BlockType', 'Outport');
for k = 1:numel(outs)
    oph = get_param(outs{k}, 'PortHandles');
    ln = get_param(oph.Inport, 'Line');
    if ln == -1, continue; end
    srcBlk = get_param(ln, 'SrcBlockHandle');
    srcName = strrep(get_param(srcBlk, 'Name'), newline, ' ');
    if isKey(nice, srcName)
        label = nice(srcName);
    elseif strcmp(get_param(srcBlk, 'BlockType'), 'SubSystem')
        label = mlfOutName(srcBlk, get_param(get_param(ln, 'SrcPortHandle'), 'PortNumber'), srcName);
    else
        label = [srcName ' out'];
    end
    safeRename(outs{k}, label);
end
end

function nameInports(sub)
ph = get_param(sub, 'PortHandles');
ins = find_system(sub, 'SearchDepth', 1, 'BlockType', 'Inport');
for k = 1:numel(ins)
    n = str2double(get_param(ins{k}, 'Port'));
    ln = get_param(ph.Inport(n), 'Line');
    if ln == -1, continue; end
    srcBlk = get_param(ln, 'SrcBlockHandle');
    srcPort = get_param(ln, 'SrcPortHandle');
    if strcmp(get_param(srcBlk, 'BlockType'), 'SubSystem')
        o = find_system(getfullname(srcBlk), 'SearchDepth', 1, 'BlockType', 'Outport', ...
            'Port', num2str(get_param(srcPort, 'PortNumber')));
        label = get_param(o{1}, 'Name');
    else
        label = strrep(get_param(srcBlk, 'Name'), newline, ' ');
    end
    safeRename(ins{k}, label);
end
end

function safeRename(blk, label)
label = regexprep(label, '[/\n]', ' ');
cands = {label, [label ' in'], [label ' (2)'], [label ' (3)']};
for c = cands
    try
        set_param(blk, 'Name', c{1});
        return;
    catch
    end
end
end

function name = mlfOutName(blk, n, fallback)
name = fallback;
try
    ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', getfullname(blk));
    d = ch.find('-isa', 'Stateflow.Data', 'Scope', 'Output', 'Port', n);
    name = d.Name;
catch
end
end

function layoutTop(mdl)
% columns left -> right in signal-flow order, then re-route every line
cols = {{'yaw_rate_cmd', 'v_fwd_cmd', 'v_right_cmd', 'vz_cmd', 'pitch_ref', 'roll_ref'}, ...
        {'Targets'}, {'Position control'}, ...
        {'Attitude control', 'Yaw control', 'Altitude control'}, {'Mixer'}, {'Plant'}};
x0 = [40 260 560 860 1160 1440];
for c = 1:numel(cols)
    y = 80;
    for k = 1:numel(cols{c})
        b = [mdl '/' cols{c}{k}];
        if strcmp(get_param(b, 'BlockType'), 'Constant')
            set_param(b, 'Position', [x0(c), y, x0(c) + 110, y + 30]);
            y = y + 70;
        else
            pc = get_param(b, 'Ports');
            h = max(90, 36 * max(pc(1), pc(2)));
            set_param(b, 'Position', [x0(c), y, x0(c) + 190, y + h]);
            y = y + h + 70;
        end
    end
end
% collect every top-level connection, delete the lines, redraw them
blks = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');
blks = blks(~strcmp(blks, mdl));
conn = {};
for k = 1:numel(blks)
    ph = get_param(blks{k}, 'PortHandles');
    for p = ph.Outport
        ln = get_param(p, 'Line');
        if ln == -1, continue; end
        conn(end + 1, :) = {p, get_param(ln, 'DstPortHandle')}; %#ok<AGROW>
        delete_line(ln);
    end
end
for k = 1:size(conn, 1)
    for d = conn{k, 2}(:)'
        add_line(mdl, conn{k, 1}, d, 'autorouting', 'smart');
    end
end
end

function addNote(mdl)
try
    notes = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'annotation');
    for k = 1:numel(notes)
        if startsWith(get_param(notes(k), 'Text'), 'Keyboard commands'), delete(notes(k)); end
    end
    note = Simulink.Annotation([mdl '/Keyboard commands (fly.m writes these) -> Targets -> ' ...
        'Position control -> Attitude, Yaw, Altitude control -> Mixer -> Plant (Simscape drone). ' ...
        'Plant feeds the measurements back. Double-click a block to look inside.']);
    note.Position = [40 20 900 50];
catch ME
    fprintf('  (note not added: %s)\n', ME.message);
end
end
