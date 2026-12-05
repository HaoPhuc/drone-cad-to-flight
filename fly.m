% FLY  Fly the drone with the keyboard, directly over the Simulink windows.
%
%   fly
%
% Loads the 'fixYawControl' model (unless already open), opens the canvas,
% opens Mechanics Explorer with the drone assembled, starts the simulation
% (paced at 1x real time) and flies it with the keyboard. No control
% window is opened: the physical key state is polled through the Win32 API
% (via MATLAB's Python interface, see keypoll.py), so key presses are
% captured no matter which window has focus and Mechanics Explorer can
% stay in front the whole time.
%
%   UP / DOWN  : altitude (z) reference, +/- 0.05 m per step
%   W / S      : pitch reference, +/- 0.5 deg per step (nose-down / nose-up)
%   A / D      : roll reference,  +/- 0.5 deg per step (left / right)
%   Q / E      : yaw reference,   +/- 1 deg per step (left / right)
%   ESC        : stop the simulation and end the flight
%
% Holding a key repeats its step about every 0.1 s. The reference values
% are written directly into the 'z_ref', 'pitch_ref' and 'roll_ref'
% Constant blocks and take effect immediately. The current references are
% shown on one updating line in the command window.
%
% Notes:
%   - Key polling is system-wide: keys also register while another
%     application (outside MATLAB) has focus, so avoid typing WASD
%     elsewhere while flying.
%   - Ctrl+C also ends the session and stops the simulation (via onCleanup).
%   - Requires the keypoll.py file next to fly.m and MATLAB's Python
%     interface (bundled Python is used automatically).
%
% WORKFLOW (numbers match the [n] section banners in the code below)
%
%       fly
%        |
%        v
%      [1] LOAD MODEL      load_system (if needed) -> open_system
%        |
%        v
%      [2] VALIDATE        verify the 3 reference blocks exist, then
%        |                 reset them to neutral takeoff (Z = takeoffZ,
%        |                 pitch = roll = 0) so stale saved values from
%        |                 an earlier session can never command the
%        |                 drone at sim start
%        v
%      [3] KEYBOARD SETUP  import keypoll.py (Python ctypes -> Win32
%        |                 GetAsyncKeyState), define key repeat gate
%        v
%      [4] START SIM       enable 1x pacing -> 'update' diagram (this
%        |                 opens Mechanics Explorer) -> 'start'
%        |                 -> onCleanup(stopIfRunning) armed
%        v
%      [5] FLIGHT LOOP  <---------------------------+
%        |  each 0.03 s tick:                       |
%        |    Esc down?  ----------------yes--> [6] |
%        |    sim no longer running? -----yes--> [6]|
%        |    per axis: key held? -> one step,      |
%        |      gated to repeat every 0.1 s         |
%        |    any change? -> set_param the 3 blocks |
%        |      + rewrite status line in cmd window |
%        +------------------------------------------+
%        |  (Esc, Ctrl+C, error, or sim end)
%        v
%      [6] SHUTDOWN       'stop', wait until 'stopped', print "Landed."
%        |
%        v
%      onCleanup stopIfRunning(): the simulation is stopped on ANY exit
%      path (normal return, Ctrl+C, or an error)
%
% DEBUGGING MAP (symptom -> phase to inspect)
%   - "Model is not loaded" style errors  -> [1]; the model file must be
%     on the MATLAB path (this folder).
%   - "Cannot find block ..."             -> [2]; a block was renamed in
%     the model? Update blockZ/blockPitch/blockRoll below.
%   - "Could not load keypoll.py ..."     -> [3]; Python interface failed
%     or keypoll.py is missing next to fly.m. Test with:
%       cd('<this folder>'); py.importlib.import_module('keypoll')
%   - Keys have no effect                 -> [5]; check the status line
%     updates when you press a key. If it does not, keypoll is not
%     seeing keys (another fly session may still be alive; or the key
%     was tapped for less than one 0.03 s tick).
%   - Drone lurches on takeoff            -> [2] now always resets the
%     references to neutral, so a lurch means the model itself: check
%     the controller / motor mixer (e.g. roll and pitch swapped, a
%     known issue in this model's mixer) or the drone's initial state.

function fly()

    % =====================================================
    % [0] CONFIGURATION
    % =====================================================

    modelName = 'fixYawControl';

    % Constant blocks holding the references that this script drives.
    % These names must match the model; see DEBUGGING MAP.
    blockZ     = [modelName '/z_ref'];
    blockPitch = [modelName '/pitch_ref'];
    blockRoll  = [modelName '/roll_ref'];
    blockYaw   = [modelName '/yaw_ref'];

    % Reference change applied per step (per key press / repeat tick)
    stepZ     = 0.05;             % meters
    stepAngle = deg2rad(0.5);     % radians (pitch / roll)
    stepYaw   = deg2rad(1);       % radians (yaw: bigger step, sluggish axis)

    % Neutral takeoff references. fly always resets the model to these
    % before starting: if a previous session's references were saved into
    % the .slx (Simulink prompts to save while the blocks hold flown
    % values), the drone would otherwise command that attitude the
    % instant the simulation starts.
    takeoffZ = 1.3;               % meters

    % How often keys are read and the model is updated (seconds).
    % Smaller = more responsive but more CPU and set_param traffic.
    pollInterval = 0.03;

    % A held key repeats its step at most once per this many seconds
    repeatTime = 0.1;

    % Win32 virtual-key codes (must match keypoll.py usage)
    vkUp    = 38;    % VK_UP
    vkDown  = 40;    % VK_DOWN
    vkW     = 87;    % VK_W
    vkA     = 65;    % VK_A
    vkS     = 83;    % VK_S
    vkD     = 68;    % VK_D
    vkQ     = 81;    % VK_Q (yaw left)
    vkE     = 69;    % VK_E (yaw right)
    vkEsc   = 27;    % VK_ESCAPE

    % =====================================================
    % [1] LOAD MODEL
    % =====================================================

    % Folder of this script; keypoll.py lives next to it and the models
    % in the models/ subfolder
    thisDir = fileparts(mfilename('fullpath'));

    % The models live in models/; put it on the MATLAB path so
    % load_system can resolve the model by name
    modelsDir = fullfile(thisDir, 'models');
    if exist(modelsDir, 'dir')
        addpath(modelsDir);
    end

    % Load the model into memory if it is not open yet (loads without
    % opening a canvas; the canvas is opened right below)
    if ~bdIsLoaded(modelName)
        load_system(modelName);
    end

    % Bring the model canvas up so the whole flight session is one command
    open_system(modelName);

    % =====================================================
    % [2] VALIDATE MODEL AND BLOCKS
    % =====================================================

    % Fail fast with a clear message if a reference block was renamed
    % or deleted, before any keyboard or simulation machinery starts
    blocks = {blockZ, blockPitch, blockRoll, blockYaw};

    for k = 1:length(blocks)
        if getSimulinkBlockHandle(blocks{k}) == -1
            error('Cannot find block: %s', blocks{k});
        end
    end

    % Validate that the blocks contain finite scalars (readReference
    % errors out if not), then overwrite them with the neutral takeoff
    % references (see takeoffZ above) and print the takeoff state
    readReference(blockZ);
    readReference(blockPitch);
    readReference(blockRoll);
    readReference(blockYaw);

    zRef     = takeoffZ;
    pitchRef = 0;
    rollRef  = 0;
    yawRef   = 0;
    set_param(blockZ,     'Value', sprintf('%.15g', zRef));
    set_param(blockPitch, 'Value', sprintf('%.15g', pitchRef));
    set_param(blockRoll,  'Value', sprintf('%.15g', rollRef));
    set_param(blockYaw,   'Value', sprintf('%.15g', yawRef));
    fprintf('Takeoff references: Z = %.2f m, pitch/roll/yaw = 0 deg.\n', ...
        takeoffZ);

    % Ticks since the first repeat step of a held key, per axis.
    % 0 = key currently up. Drives the repeat gate in pollAxis().
    held = struct('z', 0, 'pitch', 0, 'roll', 0, 'yaw', 0);

    repeatTicks = max(1, round(repeatTime / pollInterval));
    printedLen = 0;

    % =====================================================
    % [3] KEYBOARD SETUP (PYTHON / WIN32)
    % =====================================================

    try
        % Make keypoll.py importable (Python does not know this folder
        % yet) and load it once. Backslashes are replaced so the path is
        % a valid Python string literal.
        pyrun(sprintf("import sys; sys.path.insert(0, '%s')", ...
            strrep(thisDir, '\', '/')));
        keypoll = py.importlib.import_module('keypoll');
    catch ME
        error('fly:keyboard', ...
            ['Could not load keypoll.py through MATLAB''s Python ' ...
            'interface: %s'], ME.message);
    end

    % Read one key and return the reference change it should get this
    % tick. Repeat gate: a full step on the first tick of a press, then
    % one step every repeatTicks ticks while the key stays held, so a
    % held key adds 'repeatTime' worth of steps per second.
    function ds = pollAxis(vkCode, axis, stepSize)

        ds = 0;

        if logical(keypoll.key_down(int32(vkCode)))
            if held.(axis) == 0 || held.(axis) >= repeatTicks
                ds = stepSize;          % first tick, or repeat tick due
                held.(axis) = 1;
            else
                held.(axis) = held.(axis) + 1;   % waiting for next repeat
            end
        else
            held.(axis) = 0;            % key released: reset the gate
        end

    end

    % =====================================================
    % [4] START THE SIMULATION
    % =====================================================

    % --- fixed-step solver for real-time-capable flight ---
    % The model's default variable-step solver cannot keep up with 1x
    % pacing (sim time crawls far behind wall clock). Fixed-step ode4 at
    % 1 ms is what checkflight.m uses and runs fast enough to hold the
    % pace. The model's own settings are remembered and restored when the
    % session ends, so the model on disk is left exactly as it was (never
    % save the model while these runtime settings are active).
    savedSolverType = get_param(modelName, 'SolverType');
    savedSolver     = get_param(modelName, 'Solver');
    savedFixedStep  = get_param(modelName, 'FixedStep');
    set_param(modelName, 'SolverType', 'Fixed-step', ...
        'Solver', 'ode4', 'FixedStep', '1e-3');

    % Pace at 1x wall-clock time so keyboard input maps to real-world
    % flight feel instead of running as fast as the solver can
    set_param(modelName, ...
        'EnablePacing', 'on', ...
        'PacingRate', '1');

    % Start the simulation unless it is already running (e.g. the user
    % pressed Play first)
    simStatus = get_param(modelName, 'SimulationStatus');
    if ~any(strcmp(simStatus, {'running', 'paused'}))
        % Compile the diagram first: for a Simscape Multibody model this
        % opens Mechanics Explorer with the drone assembled and visible
        % before the flight starts. 'start' then reuses this compilation.
        set_param(modelName, 'SimulationCommand', 'update');
        set_param(modelName, 'SimulationCommand', 'start');
    end

    % Safety net: stop the simulation when fly ends by any path
    % (Esc, Ctrl+C, or an error). onCleanup fires automatically when
    % fly()'s workspace is destroyed.
    cleanupSim = onCleanup(@() stopIfRunning());

    function stopIfRunning()
        try
            if bdIsLoaded(modelName) && any(strcmp( ...
                    get_param(modelName, 'SimulationStatus'), ...
                    {'running', 'paused'}))
                set_param(modelName, 'SimulationCommand', 'stop');
            end
        catch
            % Model may already be gone; nothing left to stop
        end
        % Give the model its original solver settings back (they were
        % only borrowed for this flight session, see [4] above)
        try
            if bdIsLoaded(modelName)
                set_param(modelName, 'SolverType', savedSolverType, ...
                    'Solver', savedSolver, 'FixedStep', savedFixedStep);
            end
        catch
            % Restoring is best-effort only
        end
    end

    % Wait until the model is compiled and actually running ('update' and
    % 'start' return immediately; the sim spends a while in 'initializing')
    while ~strcmp(get_param(modelName, 'SimulationStatus'), 'running')
        pause(0.05);
    end

    fprintf(['Flying. Keys: Up/Down = Z, W/S = pitch, A/D = roll, ' ...
        'Q/E = yaw, Esc = stop.\n']);

    % =====================================================
    % [5] FLIGHT LOOP
    % =====================================================

    flying = true;

    while flying

        % pause() is essential twice over: it paces the loop AND yields
        % so the simulation engine can advance between polls
        pause(pollInterval);

        % --- exit checks (see workflow graph) ---

        if logical(keypoll.key_down(int32(vkEsc)))
            break;
        end

        % End the session automatically if the simulation stops for any
        % other reason (end time reached, stop button, error in the model)
        simStatus = get_param(modelName, 'SimulationStatus');
        if ~any(strcmp(simStatus, {'running', 'paused'}))
            fprintf('\nSimulation ended.\n');
            break;
        end

        % --- fold this tick's key states into reference deltas ---
        % Each pollAxis call returns +step, -step or 0 for its key; the
        % two keys of an axis are combined so opposing keys cancel.
        % Q = yaw left (-), E = yaw right (+): if the drone yaws the
        % wrong way, swap the two vkQ/vkE arguments.
        dz     = pollAxis(vkUp, 'z', stepZ) - pollAxis(vkDown, 'z', stepZ);
        dpitch = pollAxis(vkW, 'pitch', stepAngle) - pollAxis(vkS, 'pitch', stepAngle);
        droll  = pollAxis(vkD, 'roll', stepAngle) - pollAxis(vkA, 'roll', stepAngle);
        dyaw   = pollAxis(vkE, 'yaw', stepYaw) - pollAxis(vkQ, 'yaw', stepYaw);

        if dz == 0 && dpitch == 0 && droll == 0 && dyaw == 0
            continue;   % nothing held this tick: skip set_param traffic
        end

        zRef     = zRef + dz;
        pitchRef = pitchRef + dpitch;
        rollRef  = rollRef + droll;
        yawRef   = yawRef + dyaw;

        % Cap the manual pitch/roll trim at 8 deg. The model's position hold
        % can counteract at most ~8.6 deg of tilt, so letting the manual
        % trim grow past that while a key is held would let the drone
        % outrun its own return-to-home authority. 8 deg still slides the
        % drone around briskly, and it snaps back sharply on release.
        maxTilt = deg2rad(8);
        pitchRef = min(max(pitchRef, -maxTilt), maxTilt);
        rollRef  = min(max(rollRef,  -maxTilt), maxTilt);

        % Wrap the yaw reference into (-pi, pi]. The model measures yaw with
        % atan2, which jumps from +pi to -pi at the 180 deg seam; an
        % unbounded reference would then look ~360 deg away from the
        % measurement and violently spin the drone. Wrapping keeps the
        % reference on the same turn the drone is on.
        yawRef = mod(yawRef + pi, 2*pi) - pi;
        if yawRef == -pi, yawRef = pi; end  % keep a single seam edge

        % Write the new values into the Constant blocks. '%.15g' keeps the
        % exact double value; a plain num2str could lose precision.
        set_param(blockZ,     'Value', sprintf('%.15g', zRef));
        set_param(blockPitch, 'Value', sprintf('%.15g', pitchRef));
        set_param(blockRoll,  'Value', sprintf('%.15g', rollRef));
        set_param(blockYaw,   'Value', sprintf('%.15g', yawRef));

        % Rewrite the previous status line instead of printing a new one
        % (print that many backspaces first), so flying does not flood
        % the command window
        msg = sprintf(['  Z = %.2f m   Pitch = %+.1f deg   Roll = %+.1f deg' ...
            '   Yaw = %+.1f deg   [Esc = stop]'], ...
            zRef, rad2deg(pitchRef), rad2deg(rollRef), rad2deg(yawRef));
        fprintf(repmat('\b', 1, printedLen));
        fprintf('%s', msg);
        printedLen = numel(msg);

    end

    % =====================================================
    % [6] SHUTDOWN
    % =====================================================

    % Esc was pressed: stop the simulation gracefully (Ctrl+C and errors
    % never reach this point; they go through the stopIfRunning cleanup)
    if any(strcmp(get_param(modelName, 'SimulationStatus'), {'running', 'paused'}))
        set_param(modelName, 'SimulationCommand', 'stop');

        while ~strcmp(get_param(modelName, 'SimulationStatus'), 'stopped')
            pause(0.05);
        end

        fprintf('\nLanded. Simulation stopped.\n');
    end

    % The cleanupSim onCleanup object (defined in [4]) stops the
    % simulation on any exit path; it stays alive because fly() does not
    % return until shutdown finishes.

    % ==========================================
    % HELPER: READ REFERENCE FROM CONSTANT BLOCK
    % ==========================================

    function value = readReference(blockPath)

        % Read a Constant block's value and require a finite scalar.
        % get_param returns the block's Value expression as text, so it
        % is parsed with str2double and validated here rather than later.
        rawValue = get_param(blockPath, 'Value');
        value = str2double(rawValue);

        if ~isscalar(value) || ~isfinite(value)
            error('Constant block must contain a numeric scalar: %s', ...
                blockPath);
        end

    end

end
