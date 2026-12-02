% FLY  Interactive keyboard control of drone references in a running Simulink model.
%
% Opens a small figure window and lets the pilot adjust the altitude, pitch
% and roll reference values of the loaded 'fixYawControl' model with the
% keyboard while the simulation runs:
%
%   UP / DOWN  : altitude (z) reference, +/- 0.05 m per press
%   W / S      : pitch reference, +/- 0.5 deg per press
%   A / D      : roll reference,  +/- 0.5 deg per press
%
% The values are written directly into the 'z_ref', 'pitch_ref' and
% 'roll_ref' Constant blocks, so they take effect immediately in the
% running simulation. The model must be started manually beforehand; the
% simulation is paced in real time (1x) so key presses feel natural.
%
% Run inside the MATLAB command window after loading and starting the
% model:  fly

function fly()

    % ==========================================
    % MODEL CONFIGURATION
    % ==========================================

    modelName = 'fixYawControl';

    % Constant blocks holding the references that this script drives
    blockZ     = [modelName '/z_ref'];
    blockPitch = [modelName '/pitch_ref'];
    blockRoll  = [modelName '/roll_ref'];

    % ==========================================
    % REFERENCE CONFIGURATION
    % ==========================================

    % Increment applied per key press
    stepZ = 0.05;                  % meters per key press
    stepAngle = deg2rad(0.5);        % radians per key press

    % ==========================================
    % CHECK MODEL AND BLOCKS
    % ==========================================

    if ~bdIsLoaded(modelName)
        error('Model is not loaded: %s', modelName);
    end

    blocks = {blockZ, blockPitch, blockRoll};

    for k = 1:length(blocks)
        if getSimulinkBlockHandle(blocks{k}) == -1
            error('Cannot find block: %s', blocks{k});
        end
    end

    % Read initial references from Constant blocks. zRef/pitchRef/rollRef
    % live in this function's workspace and are shared with the nested
    % callbacks below, so they stay in sync with the model.
    zRef     = readReference(blockZ);
    pitchRef = readReference(blockPitch);
    rollRef  = readReference(blockRoll);

    % Pace the simulation at 1x wall-clock time so keyboard input maps to
    % real-world flight feel instead of running as fast as the solver can
    set_param(modelName, ...
        'EnablePacing', 'on', ...
        'PacingRate', '1');

    % ==========================================
    % CREATE KEYBOARD CONTROL WINDOW
    % ==========================================

    fig = figure( ...
        'Name', 'Drone Reference Controller', ...
        'NumberTitle', 'off', ...
        'MenuBar', 'none', ...
        'ToolBar', 'none', ...
        'Resize', 'off', ...
        'Position', [400 350 400 280], ...
        'WindowKeyPressFcn', @onKeyPress);

    statusText = uicontrol(fig, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.05 0.05 0.90 0.90], ...
        'FontSize', 11, ...
        'HorizontalAlignment', 'left', ...
        'String', '');

    updateDisplay();

    % ==========================================
    % KEYBOARD CALLBACK
    % ==========================================

    function onKeyPress(~, event)

        % Only respond while the simulation is running or paused
        simStatus = get_param(modelName, 'SimulationStatus');

        if ~any(strcmp(simStatus, {'running', 'paused'}))
            set(statusText, 'String', ...
                'Start Simulink simulation first.');
            return;
        end

        % Determine reference to update
        switch event.Key

            case 'uparrow'
                targetBlock = blockZ;
                newValue = zRef + stepZ;
                refType = 'z';

            case 'downarrow'
                targetBlock = blockZ;
                newValue = zRef - stepZ;
                refType = 'z';

            case 'w'
                % 'w' pitches nose-down: pitch reference decreases
                targetBlock = blockPitch;
                newValue = pitchRef - stepAngle;
                refType = 'pitch';

            case 's'
                % 's' pitches nose-up: pitch reference increases
                targetBlock = blockPitch;
                newValue = pitchRef + stepAngle;
                refType = 'pitch';

            case 'a'
                % 'a' rolls left: roll reference decreases
                targetBlock = blockRoll;
                newValue = rollRef - stepAngle;
                refType = 'roll';

            case 'd'
                % 'd' rolls right: roll reference increases
                targetBlock = blockRoll;
                newValue = rollRef + stepAngle;
                refType = 'roll';

            otherwise
                return;

        end

        % Write the new value into the Constant block. '%.15g' keeps the
        % exact double value; a plain num2str could lose precision.
        try

            set_param(targetBlock, ...
                'Value', sprintf('%.15g', newValue));

            % Update local reference variable
            switch refType

                case 'z'
                    zRef = newValue;

                case 'pitch'
                    pitchRef = newValue;

                case 'roll'
                    rollRef = newValue;

            end

            updateDisplay();

        catch ME

            set(statusText, 'String', ...
                sprintf('Update error:\n%s', ME.message));

            warning('%s', ME.message);

        end

    end

    % ==========================================
    % READ REFERENCE FROM CONSTANT BLOCK
    % ==========================================

    function value = readReference(blockPath)

        % Read a Constant block's value and require a finite scalar
        rawValue = get_param(blockPath, 'Value');
        value = str2double(rawValue);

        if ~isscalar(value) || ~isfinite(value)
            error('Constant block must contain a numeric scalar: %s', ...
                blockPath);
        end

    end

    % ==========================================
    % DISPLAY CURRENT REFERENCES
    % ==========================================

    function updateDisplay()

        % Show references in both degrees and radians, plus the key map
        statusString = sprintf([ ...
            'DRONE REFERENCE CONTROLLER\n\n' ...
            'Altitude Z : %.2f m\n' ...
            'Pitch      : %.2f deg  (%.4f rad)\n' ...
            'Roll       : %.2f deg  (%.4f rad)\n\n' ...
            'UP / DOWN  : Z       +/- %.2f m\n' ...
            'W / S      : Pitch   +/- %.1f deg\n' ...
            'A / D      : Roll    +/- %.1f deg'], ...
            zRef, ...
            rad2deg(pitchRef), pitchRef, ...
            rad2deg(rollRef), rollRef, ...
            stepZ, ...
            rad2deg(stepAngle), ...
            rad2deg(stepAngle));

        set(statusText, 'String', statusString);

    end

end
