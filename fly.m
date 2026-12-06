% FLY  Fly the drone with the keyboard.
%
%   fly
%
% Loads the 'fixYawControl' model, opens Mechanics Explorer, starts the
% simulation at 1x real time and hands you the keyboard. Keys are read
% system-wide through keypoll.py, so any window can have focus.
%
%   W / S      : fly forward / backward (along the drone's nose)
%   A / D      : fly left / right       (relative to the nose)
%   UP / DOWN  : climb / descend
%   Q / E      : turn left / right
%   SHIFT      : hold for Sport mode (faster)
%   ESC        : stop
%
% Speeds (DJI Mavic 3 class, see SPEEDS below):
%   Normal: 15 m/s horizontal, 6 m/s up/down, 90 deg/s turn
%   Sport : 21 m/s horizontal, 8 m/s up, 6 m/s down, 120 deg/s turn
%
% How it works: every key is a RATE command. While a key is held, fly
% writes a speed into the model (v_fwd_cmd, v_right_cmd, vz_cmd,
% yaw_rate_cmd); the model integrates it into the target position /
% altitude / heading, with acceleration limits and feedforward, so the
% drone reacts immediately and stops where you let go. fly only writes when
% a key changes, so the model is not flooded with parameter updates.
%
% The status line shows "RT x1.00": simulated seconds per real second. If
% it drops well below 1 the simulation cannot keep up with real time and
% everything feels slow/delayed (close other programs, or shrink the
% Mechanics Explorer window).
%
% If fly complains that v_fwd_cmd is missing, run upgradeModel once (addpath tools; upgradeModel).

function fly()

    % =====================================================
    % [0] CONFIGURATION
    % =====================================================

    modelName = 'fixYawControl';
    blk = @(n) [modelName '/' n];

    % SPEEDS (m/s, deg/s)            normal  sport
    speed.horizontal = [15 21];
    speed.up         = [6  8];
    speed.down       = [6  6];
    speed.yaw        = [90 120];      % yaw ramps at 0.9 rad/s^2 (airframe limit)

    pollInterval = 0.02;   % s between key reads

    % Win32 key codes, in the bit order used for keypoll.keys_down
    keyNames = {'W', 'S', 'A', 'D', 'Up', 'Down', 'Q', 'E', 'Shift', 'Esc'};
    keyCodes = [87 83 65 68 38 40 81 69 16 27];

    % =====================================================
    % [1] LOAD MODEL, CHECK BLOCKS, NEUTRAL START
    % =====================================================

    thisDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(thisDir, 'models'));
    % Simulink build files (fixYawControl.slxc, slprj/) go to build/
    Simulink.fileGenControl('set', 'CacheFolder', fullfile(thisDir, 'build'), ...
        'CodeGenFolder', fullfile(thisDir, 'build'), 'createDir', true);
    if ~bdIsLoaded(modelName)
        load_system(modelName);
    end
    open_system(modelName);

    cmdBlocks = {'v_fwd_cmd', 'v_right_cmd', 'vz_cmd', 'yaw_rate_cmd'};
    for k = 1:numel(cmdBlocks)
        if getSimulinkBlockHandle(blk(cmdBlocks{k})) == -1
            error('fly:oldModel', ['The model has no %s block. Run upgradeModel ' ...
                'once (it adds the rate inputs and tests the result).'], cmdBlocks{k});
        end
    end
    for k = 1:numel(cmdBlocks)
        writeValue(blk(cmdBlocks{k}), 0);
    end
    writeValue(blk('pitch_ref'), 0);
    writeValue(blk('roll_ref'), 0);
    last = zeros(1, 4);   % last written [fwd right vz yawrate]
    fprintf('Takeoff to 1.3 m, heading 0, home (0, 0).\n');

    % =====================================================
    % [2] KEYBOARD
    % =====================================================

    try
        % (dont_write_bytecode: no __pycache__ folder next to keypoll.py)
        pyrun(sprintf("import sys; sys.dont_write_bytecode = True; sys.path.insert(0, '%s')", ...
            strrep(thisDir, '\', '/')));
        keypoll = py.importlib.import_module('keypoll');
        keypoll = py.importlib.reload(keypoll);   % pick up keys_down if an old copy was loaded
        pyCodes = py.list(num2cell(int32(keyCodes)));
        keypoll.keys_down(pyCodes);
    catch ME
        error('fly:keyboard', ...
            'Could not load keypoll.py through MATLAB''s Python interface: %s', ME.message);
    end

    % =====================================================
    % [3] START THE SIMULATION
    % =====================================================

    % Borrowed for the session and given back afterwards: fixed-step ode4
    % @ 1 ms keeps up with real time, Simscape logging off (costs speed).
    % Never save the model while these are active.
    borrowNames = {'SolverType', 'Solver', 'FixedStep', 'EnablePacing', ...
        'PacingRate', 'SimscapeLogType'};
    borrowSaved = cellfun(@(n) get_param(modelName, n), borrowNames, 'UniformOutput', false);
    set_param(modelName, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '1e-3');
    set_param(modelName, 'EnablePacing', 'on', 'PacingRate', '1', 'SimscapeLogType', 'none');

    cleanupSim = onCleanup(@() stopAndRestore()); %#ok<NASGU>

    if ~any(strcmp(get_param(modelName, 'SimulationStatus'), {'running', 'paused'}))
        set_param(modelName, 'SimulationCommand', 'update');  % opens Mechanics Explorer
        set_param(modelName, 'SimulationCommand', 'start');
    end
    while ~strcmp(get_param(modelName, 'SimulationStatus'), 'running')
        pause(0.05);
    end

    fprintf(['Flying. W/S fwd/back, A/D left/right, Up/Down climb/descend, ' ...
        'Q/E turn, hold Shift = Sport, Esc = stop.\n']);

    % =====================================================
    % [4] FLIGHT LOOP
    % =====================================================

    printedLen = 0;
    heading = 0;                 % for display only (deg, integrated here)
    tWall = tic; tLast = 0;
    simT0 = get_param(modelName, 'SimulationTime');
    rtf = 1; rtfTimer = tic; rtfSim = simT0;

    while true
        pause(pollInterval);

        mask = double(keypoll.keys_down(pyCodes));
        down = bitand(mask, 2.^(0:numel(keyCodes) - 1)) > 0;
        key = cell2struct(num2cell(down), keyNames, 2);

        if key.Esc, break; end
        if ~any(strcmp(get_param(modelName, 'SimulationStatus'), {'running', 'paused'}))
            fprintf('\nSimulation ended.\n');
            break;
        end

        mode = 1 + key.Shift;    % 1 = normal, 2 = sport
        fwd   = key.W - key.S;
        right = key.D - key.A;
        h = speed.horizontal(mode);
        if fwd ~= 0 && right ~= 0, h = h / sqrt(2); end   % same speed on diagonals
        cmd = [fwd * h, right * h, ...
            key.Up * speed.up(mode) - key.Down * speed.down(mode), ...
            deg2rad((key.Q - key.E) * speed.yaw(mode))];   % Q = left = +yaw

        changed = cmd ~= last;
        for k = find(changed)
            writeValue(blk(cmdBlocks{k}), cmd(k));
        end
        last = cmd;

        % display bookkeeping
        tNow = toc(tWall);
        heading = mod(heading + rad2deg(cmd(4)) * (tNow - tLast) + 180, 360) - 180;
        tLast = tNow;
        refresh = any(changed);
        if toc(rtfTimer) > 1
            simNow = get_param(modelName, 'SimulationTime');
            rtf = (simNow - rtfSim) / toc(rtfTimer);
            rtfSim = simNow; rtfTimer = tic;
            refresh = true;
        end
        if ~refresh
            continue;   % redrawing the command window every tick costs time
        end

        modes = {'Normal', 'Sport '};
        msg = sprintf(['  %s  fwd %+5.1f  right %+5.1f  up %+4.1f m/s  ' ...
            'turn %+4.0f deg/s  heading~%+4.0f  RT x%.2f  [Esc = stop]'], ...
            modes{mode}, cmd(1), cmd(2), cmd(3), rad2deg(cmd(4)), heading, rtf);
        fprintf(repmat('\b', 1, printedLen));
        fprintf('%s', msg);
        printedLen = numel(msg);
    end

    % =====================================================
    % [5] SHUTDOWN
    % =====================================================

    if any(strcmp(get_param(modelName, 'SimulationStatus'), {'running', 'paused'}))
        set_param(modelName, 'SimulationCommand', 'stop');
        while ~strcmp(get_param(modelName, 'SimulationStatus'), 'stopped')
            pause(0.05);
        end
        fprintf('\nLanded. Simulation stopped.\n');
    end

    % ---------------------------------------------------------------

    function stopAndRestore()
        try
            if bdIsLoaded(modelName) && any(strcmp( ...
                    get_param(modelName, 'SimulationStatus'), {'running', 'paused'}))
                set_param(modelName, 'SimulationCommand', 'stop');
                t0 = tic;
                while ~strcmp(get_param(modelName, 'SimulationStatus'), 'stopped') && toc(t0) < 10
                    pause(0.05);
                end
            end
        catch
        end
        try
            if bdIsLoaded(modelName)
                for i = 1:numel(cmdBlocks)      % never leave a command running
                    writeValue(blk(cmdBlocks{i}), 0);
                end
                set_param(modelName, 'SolverType', borrowSaved{1}, ...
                    'Solver', borrowSaved{2}, 'FixedStep', borrowSaved{3});
                for i = 4:numel(borrowNames)
                    set_param(modelName, borrowNames{i}, borrowSaved{i});
                end
            end
        catch
        end
    end

end

function writeValue(blockPath, value)
    set_param(blockPath, 'Value', sprintf('%.15g', value));
end
