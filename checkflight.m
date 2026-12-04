% CHECKFLIGHT  2-second diagnostic flight: why doesn't the drone fly?
%
%   checkflight
%
% Runs the fixYawControl model for 2 seconds from a neutral takeoff state
% (pacing off, fixed-step solver, lighter propeller aerodynamics - all
% in-memory, so it is quick) and prints what happened: joint position,
% angular velocity, and each propeller's spin and thrust, with automatic
% verdicts:
%
%   [SINKING]    a translational axis dropped: some propellers thrust
%                downward (spin/thrust sign mismatch)
%   [DIVERGING]  angular velocity grew: an attitude/yaw loop is unstable
%                (prime suspect: the -100 yaw-rate damper sign)
%   [DRIFT]      a translational axis slid sideways
%   [SOLVER]     NaN values: the 1 ms fixed step is too large
%
% The model's current in-memory state is used, so run it right after
% making changes. The model is left dirty (solver/references changed);
% do not save it afterwards unless you want those diagnostic settings.

function checkflight()

    modelName = 'fixYawControl';
    runTime = '2';        % seconds of simulated time
    lightAero = true;     % coarsen propeller discretization for speed

    % --- prepare the model -------------------------------------------

    % Models live in models/ next to this script
    thisDir = fileparts(mfilename('fullpath'));
    modelsDir = fullfile(thisDir, 'models');
    if exist(modelsDir, 'dir')
        addpath(modelsDir);
    end

    if ~bdIsLoaded(modelName)
        load_system(modelName);
    end

    % If a simulation is going, stop it first
    if any(strcmp(get_param(modelName, 'SimulationStatus'), ...
            {'running', 'paused'}))
        set_param(modelName, 'SimulationCommand', 'stop');
        pause(0.5);
    end

    % Neutral takeoff references
    set_param([modelName '/z_ref'],     'Value', '1.3');
    set_param([modelName '/pitch_ref'], 'Value', '0');
    set_param([modelName '/roll_ref'],  'Value', '0');
    set_param([modelName '/yaw_ref'],   'Value', '0');

    % Untethered fast run
    set_param(modelName, 'EnablePacing', 'off');
    set_param(modelName, 'StopTime', runTime);

    % Speed: fixed-step solver. The propellers use the Constant thrust
    % parameterization, so the forces are smooth and a plain fixed-step
    % integrator at 1 ms is stable and much faster than the variable-step
    % auto solver. In-memory only; the model file is not changed.
    set_param(modelName, 'SolverType', 'Fixed-step');
    set_param(modelName, 'Solver', 'ode4');
    set_param(modelName, 'FixedStep', '1e-3');

    % Lighter propeller aerodynamics for diagnostic speed (in-memory only)
    if lightAero
        props = find_system(modelName, 'Regexp', 'on', 'Name', 'Propeller');
        for i = 1:numel(props)
            try
                set_param(props{i}, 'n_azimuthal_discretization', '3');
                set_param(props{i}, 'n_blade_discretization', '4');
            catch
                % parameter not present on this block revision
            end
        end
    end

    % Log all Simscape variables so the joint state can be read back
    set_param(modelName, 'SimscapeLogType', 'all');

    % --- run ----------------------------------------------------------

    fprintf('Running %s s of simulated flight...\n', runTime);
    out = sim(modelName);
    fprintf('Done.\n\n');

    % --- interpret ----------------------------------------------------
    % Simscape log nodes are reached by name: the 6-DOF Joint block logs
    % as x6_DOF_Joint (leading digit -> x, spaces/dashes -> underscores).

    simlog = out.simlog;

    try
        j = simlog.x6_DOF_Joint;
    catch
        fprintf(['Could not find x6_DOF_Joint in the simulation log; ' ...
            'check the block name in the model.\n']);
        disp('CHECKFLIGHT_DONE');
        return;
    end

    % Translational position of the body frame
    prims  = {'Px', 'Py', 'Pz'};
    labels = {'x (m)', 'y (m)', 'z (m)'};
    pos = cell(1, 3);

    fprintf('--- joint position (start -> end | min..max) ---\n');
    for i = 1:3
        v = squeeze(j.(prims{i}).p.series.values);
        pos{i} = v(:);
        fprintf('  %-8s %10.4g -> %10.4g  [%10.4g .. %10.4g]\n', ...
            labels{i}, v(1), v(end), min(v), max(v));
    end

    % Angular velocity of the body frame (rad/s), 3 columns
    w = squeeze(j.S.w.series.values);

    fprintf('\n--- angular velocity (rad/s) ---\n');
    if isvector(w)
        fprintf('  w end = [%g]\n', w(end));
    else
        fprintf('  w end   = [%g %g %g]\n', w(end, 1), w(end, 2), w(end, 3));
        fprintf('  w max|.|= [%g %g %g]\n', max(abs(w(:, 1))), ...
            max(abs(w(:, 2))), max(abs(w(:, 3))));
    end

    % --- verdicts -----------------------------------------------------

    fprintf('\n--- verdicts ---\n');

    % NaN check first: NaNs mean the integrator blew up
    anyNaN = false;
    for i = 1:3
        if any(isnan(pos{i}))
            fprintf(['  [SOLVER] %s went NaN - the 1 ms fixed step is ' ...
                'too large for the current dynamics. Re-run with ' ...
                'FixedStep = 5e-4 in checkflight.m.\n'], labels{i});
            anyNaN = true;
        end
    end

    if ~anyNaN
        % Sinking: any axis lost height/distance
        if pos{3}(end) < pos{3}(1) - 0.1
            fprintf(['  [SINKING] z dropped from %.3g to %.3g m: some ' ...
                'propellers are thrusting downward. Check the propeller ' ...
                'thrust table below for a negative thrust, and the ' ...
                'spin/thrust sign convention (direction parameter vs ' ...
                'gain sign).\n'], pos{3}(1), pos{3}(end));
        else
            fprintf('  [OK] z held or climbed; thrust is upward.\n');
        end

        % Lateral drift
        for i = 1:2
            if abs(pos{i}(end) - pos{i}(1)) > 0.3
                fprintf(['  [DRIFT] %s slid %.3g m in 2 s with zero ' ...
                    'roll/pitch references: attitude control or mixer ' ...
                    'axis mapping is off (e.g. roll and pitch swapped ' ...
                    'in the mixer).\n'], labels{i}, ...
                    pos{i}(end) - pos{i}(1));
            end
        end

        % Yaw / attitude divergence: angular velocity growing unbounded
        if ismatrix(w) && size(w, 2) == 3
            wz = w(:, 3);
            if max(abs(wz)) > 3 || abs(wz(end)) > 1
                fprintf(['  [DIVERGING] yaw rate reached %.3g rad/s: ' ...
                    'the yaw loop is unstable - the -100 yaw-rate ' ...
                    'damper sign does not match the torque direction. ' ...
                    'Try flipping the sign of Gain (100) or of all ' ...
                    'four u_yaw terms in the mixer.\n'], max(abs(wz)));
            end
            for c = [1 2]
                if max(abs(w(:, c))) > 3
                    fprintf(['  [DIVERGING] angular rate about axis %d ' ...
                        'reached %.3g rad/s: roll or pitch loop is ' ...
                        'unstable (PID gains or mixer sign).\n'], ...
                        c, max(abs(w(:, c))));
                end
            end
        end

        if pos{3}(end) >= pos{3}(1) + 0.8
            fprintf(['  [NOTE] z rose %.3g m in 2 s toward the 1.3 m ' ...
                'reference - climbing as commanded.\n'], ...
                pos{3}(end) - pos{3}(1));
        end
    end

    % Propeller signals: counter-rotation and thrust sanity check
    fprintf('\n--- propeller signals (last value) ---\n');
    propNames = {'Aerodynamic_Propeller', 'Aerodynamic_Propeller1', ...
        'Aerodynamic_Propeller2', 'Aerodynamic_Propeller3'};
    for i = 1:4
        try
            n = simlog.(propNames{i});
            wv = squeeze(n.w_in.series.values);
            tv = squeeze(n.Th_out.series.values);
            if isvector(tv)
                fprintf('  %-24s w_in=%10.4g   thrust=%10.4g\n', ...
                    propNames{i}, wv(end), tv(end));
            else
                fprintf('  %-24s w_in=%10.4g   thrust=[%g %g %g]\n', ...
                    propNames{i}, wv(end), tv(1, 1), tv(1, 2), tv(1, 3));
            end
        catch
            fprintf('  %s: (log node not found)\n', propNames{i});
        end
    end

    disp('CHECKFLIGHT_DONE');
end
