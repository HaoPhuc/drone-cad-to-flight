function [ok, results] = flighttest(which, mdl, quiet)
% FLIGHTTEST  Scripted flight checks for the drone model (no keyboard).
%
%   flighttest                       % run every check
%   flighttest({'hover','sprint'})
%   [ok, results] = flighttest(which, mdl, quiet)
%
% Each check "presses keys" by feeding the model's command inputs the way
% fly.m does (v_fwd_cmd, v_right_cmd, vz_cmd in m/s, yaw_rate_cmd in rad/s)
% and prints PASS/FAIL with what it measured:
%
%   hover       no input                          drift < 2 cm, z within 5 cm
%   forward     W at 1 m/s for 2 s                ends 2 m ahead of the nose
%   strafe      D at 1 m/s for 2 s                ends 2 m to the right
%   sprint      W at 15 m/s for 6 s (normal mode) ends 90 m ahead, tilt <= 36 deg
%   yawforward  turn left 90 deg (45 deg/s), then W          ends 2 m along the NEW nose
%   turnmove    W at 5 m/s while turning left 90 (45 deg/s)  heading 90, stops cleanly
%   yawseam     keep turning left through 180     no long-way spin back
%   climb       Up at 6 m/s for 2 s               ends 12 m higher, small overshoot
%   climbyaw    Up 1 m/s for 1 s + turn right 30  no sideways drift
%   yawrate     Q at 90 deg/s for 2 s             lag and overshoot at release
%
% "delay" numbers: time from key press until the drone reaches half the
% commanded speed, and from key release until it has (almost) stopped.
%
% The command blocks are temporarily fed from From Workspace blocks, the
% sim runs on fixed-step ode4 @ 1 ms with Simscape logging, everything is
% read from the 6-DOF joint log on ONE time base, and afterwards the model
% is put back exactly as it was. Output also goes to logs/flighttest.txt.
% Run from the project root with: addpath tools; flighttest

if nargin < 2 || isempty(mdl), mdl = 'fixYawControl'; end
if nargin < 3, quiet = false; end
allCases = {'hover', 'forward', 'strafe', 'sprint', 'yawforward', 'turnmove', ...
    'yawseam', 'climb', 'climbyaw', 'yawrate'};
if nargin < 1 || isempty(which), which = allCases; end
if ischar(which) || isstring(which), which = cellstr(which); end

% this file lives in tools/; the project root is one folder up
thisDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(thisDir, 'models'));
% Simulink build files (fixYawControl.slxc, slprj/) go to build/ instead of
% cluttering the project root
Simulink.fileGenControl('set', 'CacheFolder', fullfile(thisDir, 'build'), ...
    'CodeGenFolder', fullfile(thisDir, 'build'), 'createDir', true);

if ~bdIsLoaded(mdl), load_system(mdl); end
if getSimulinkBlockHandle([mdl '/v_fwd_cmd']) == -1
    error('flighttest:oldModel', 'Model has no v_fwd_cmd block: run tools/upgradeModel first.');
end

ownDiary = strcmp(get(0, 'Diary'), 'off');
if ownDiary
    logDir = fullfile(thisDir, 'logs');
    if ~exist(logDir, 'dir'), mkdir(logDir); end
    logFile = fullfile(logDir, 'flighttest.txt');
    if exist(logFile, 'file'), delete(logFile); end
    diary(logFile);
end

names = {'SolverType', 'Solver', 'FixedStep', 'StopTime', 'EnablePacing', ...
    'SimscapeLogType', 'SimscapeLogLimitData', 'SimscapeLogDecimation'};
saved = cellfun(@(n) get_param(mdl, n), names, 'UniformOutput', false);
dirtyBefore = get_param(mdl, 'Dirty');
H = struct('name', {}, 'const', {}, 'tst', {}, 'dst', {});
explorerSetting = '';
results = struct('name', {}, 'pass', {}, 'msg', {}, 'm', {});

% (cleanup is done with try/catch, not onCleanup: an onCleanup in a
% function with nested functions runs after the shared variables are gone)
try
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '1e-3');
    set_param(mdl, 'EnablePacing', 'off', 'SimscapeLogType', 'all', ...
        'SimscapeLogLimitData', 'off', 'SimscapeLogDecimation', 10);
    try   % don't pop up Mechanics Explorer for every test sim
        explorerSetting = get_param(mdl, 'SimMechanicsOpenEditorOnUpdate');
        set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
    catch
    end
    attachHarness();

    if ~quiet, fprintf('\nFLIGHTTEST  %s  (%s)\n', mdl, char(datetime('now'))); end
    for i = 1:numel(which)
        c = caseDef(which{i});
        tic;
        try
            d = runCase(c);
            [p, msg, m] = c.check(d);
        catch ME
            p = false; m = struct();
            msg = ['ERROR: ' strrep(getReport(ME, 'extended', 'hyperlinks', 'off'), newline, ' | ')];
        end
        results(end+1) = struct('name', which{i}, 'pass', p, 'msg', msg, 'm', m); %#ok<AGROW>
        tag = 'FAIL'; if p, tag = 'PASS'; end
        if ~quiet, fprintf('  [%s] %-10s %s  (%.0f s)\n', tag, which{i}, msg, toc); end
    end
    ok = all([results.pass]);
    if ~quiet
        if ok, fprintf('ALL CHECKS PASSED\n'); else, fprintf('SOME CHECKS FAILED\n'); end
    end
catch MEouter
    finish();
    rethrow(MEouter);
end
finish();

% =====================================================================
    function c = caseDef(name)
        c = struct('T', 8, 'vF', [0 0], 'vR', [0 0], 'vz', [0 0], 'yr', [0 0], 'check', []);
        d90 = pi/2;
        switch name
            case 'hover'
                c.T = 10; c.check = @checkHover;
            case 'forward'
                c.T = 10; c.vF = [0 0; 4 1; 6 0];
                c.check = @(d) checkMove(d, [0 2], 4, 6, 1);
            case 'strafe'
                c.T = 10; c.vR = [0 0; 4 1; 6 0];
                c.check = @(d) checkMove(d, [2 0], 4, 6, 1);
            case 'sprint'
                c.T = 18; c.vF = [0 0; 4 15; 10 0];
                c.check = @(d) checkMove(d, [0 90], 4, 10, 15);
            case 'yawforward'
                c.T = 12; c.yr = [0 0; 1 d90/2; 3 0]; c.vF = [0 0; 5 1; 7 0];
                c.check = @checkYawForward;
            case 'turnmove'
                c.T = 14; c.vF = [0 0; 3 5; 7 0]; c.yr = [0 0; 4 d90/2; 6 0];
                c.check = @checkTurnMove;
            case 'yawseam'
                c.T = 9; c.yr = [0 0; 0.5 deg2rad(50); 0.5 + 210/50 0];
                c.check = @checkSeam;
            case 'climb'
                c.T = 12; c.vz = [0 0; 4 6; 6 0];
                c.check = @checkClimb;
            case 'climbyaw'
                c.T = 10; c.vz = [0 0; 4 1; 5 0]; c.yr = [0 0; 4 -pi/6; 5 0];
                c.check = @checkClimbYaw;
            case 'yawrate'
                c.T = 9; c.yr = [0 0; 3 deg2rad(90); 5 0];
                c.check = @checkYawRate;
            otherwise
                error('flighttest:case', 'Unknown check: %s', name);
        end
    end

% =====================================================================
    function d = runCase(c)
        t = (0:0.01:c.T)';
        assignin('base', 'tst_v_fwd_cmd', [t zoh(c.vF, t)]);
        assignin('base', 'tst_v_right_cmd', [t zoh(c.vR, t)]);
        assignin('base', 'tst_vz_cmd', [t zoh(c.vz, t)]);
        assignin('base', 'tst_yaw_rate_cmd', [t zoh(c.yr, t)]);
        set_param(mdl, 'StopTime', num2str(c.T));
        out = sim(mdl);
        try
            j = out.simlog.Plant.x6_DOF_Joint;   % tidied model
        catch
            j = out.simlog.x6_DOF_Joint;         % flat model
        end
        d.t = col(j.Px.p.series.time);
        d.x = col(j.Px.p.series.values('m'));
        d.y = col(j.Py.p.series.values('m'));
        d.z = col(j.Pz.p.series.values('m'));
        [d.yaw, d.tilt] = getAttitude(j, d.t);
        if any(isnan([d.x; d.y; d.z]))
            error('flighttest:nan', 'Position went NaN (solver blew up).');
        end
    end

% ----------------------------- checks --------------------------------
    function [p, msg, m] = checkHover(d)
        m.drift = hypot(d.x(end), d.y(end));
        m.zerr = abs(d.z(end) - 1.3);
        p = m.drift < 0.02 && m.zerr < 0.05;
        msg = sprintf('drift %.1f mm, z at 3/6/10 s = %.3f/%.3f/%.3f m (max %.3f)', ...
            1000 * m.drift, zAt(d, 3), zAt(d, 6), d.z(end), max(d.z));
    end

    function [p, msg, m] = checkMove(d, target, tPress, tRelease, vCmd)
        dir = target / norm(target);
        along = d.x * dir(1) + d.y * dir(2);
        v = gradient(along, d.t);
        m.err = hypot(d.x(end) - target(1), d.y(end) - target(2));
        m.overshoot = max(along) - norm(target);
        m.zdip = zAt(d, tPress) - min(d.z(d.t >= tPress));
        m.maxTilt = max(d.tilt);
        m.vmax = max(v);
        m.startDelay = firstAfter(d.t, v >= 0.5 * vCmd, tPress) - tPress;
        m.stopDelay = firstAfter(d.t, abs(v) < 0.05 * vCmd, tRelease) - tRelease;
        tolErr = max(0.10, 0.003 * norm(target));
        p = m.err < tolErr && m.overshoot < max(0.15, 0.01 * norm(target)) && ...
            m.zdip < 0.15 && m.maxTilt <= 36;
        msg = sprintf(['end (%+.2f, %+.2f) m, target (%+.0f, %+.0f), top speed %.1f m/s, ' ...
            'overshoot %.0f mm, alt dip %.0f mm, max tilt %.0f deg, ' ...
            'delay: half speed %.2f s after press, stopped %.2f s after release'], ...
            d.x(end), d.y(end), target(1), target(2), m.vmax, 1000 * m.overshoot, ...
            1000 * m.zdip, m.maxTilt, m.startDelay, m.stopDelay);
    end

    function [p, msg, m] = checkYawForward(d)
        m.yawEnd = rad2deg(d.yaw(end));
        m.err = hypot(d.x(end) + 2, d.y(end));
        p = abs(m.yawEnd - 90) < 3 && m.err < 0.10;
        msg = sprintf('heading %.1f deg (want +90 = nose at -x), end (%+.2f, %+.2f) m (want (-2, 0))', ...
            m.yawEnd, d.x(end), d.y(end));
    end

    function [p, msg, m] = checkTurnMove(d)
        m.yawEnd = rad2deg(d.yaw(end));
        last = d.t >= d.t(end) - 1;
        m.settled = max(hypot(d.x(last) - d.x(end), d.y(last) - d.y(end)));
        m.maxTilt = max(d.tilt);
        p = abs(m.yawEnd - 90) < 3 && m.settled < 0.02 && m.maxTilt <= 36 && d.x(end) < 0;
        msg = sprintf('heading %.1f deg, end (%+.1f, %+.1f) m (curved left), max tilt %.0f deg, last-second motion %.0f mm', ...
            m.yawEnd, d.x(end), d.y(end), m.maxTilt, 1000 * m.settled);
    end

    function [p, msg, m] = checkSeam(d)
        u = rad2deg(unwrap(d.yaw));
        m.yawEndUnwrapped = u(end);
        m.drift = hypot(d.x(end), d.y(end));
        p = abs(m.yawEndUnwrapped - 210) < 5 && m.drift < 0.10;
        msg = sprintf('total turn %.0f deg (want +210), drift %.0f mm', m.yawEndUnwrapped, 1000 * m.drift);
    end

    function [p, msg, m] = checkClimb(d)
        target = 1.3 + 12;
        vz = gradient(d.z, d.t);
        m.err = abs(d.z(end) - target);
        m.overshoot = max(d.z) - target;
        bad = find(abs(d.z - target) > 0.05, 1, 'last');
        m.settle = d.t(min(bad + 1, numel(d.t))) - 6;
        if m.settle > d.t(end) - 6 - 0.05, m.settle = Inf; end
        m.startDelay = firstAfter(d.t, vz >= 3, 4) - 4;
        m.drift = hypot(d.x(end), d.y(end));
        p = m.err < 0.05 && m.overshoot < 0.15 && m.drift < 0.03;
        msg = sprintf(['z end %.3f m (target %.1f), overshoot %.0f mm, within 5 cm %.2f s ' ...
            'after release, half speed %.2f s after press, xy drift %.1f mm'], ...
            d.z(end), target, 1000 * m.overshoot, m.settle, m.startDelay, 1000 * m.drift);
    end

    function [p, msg, m] = checkClimbYaw(d)
        k = find(d.t >= 4, 1);
        m.drift = hypot(d.x(end) - d.x(k), d.y(end) - d.y(k));
        m.yawEnd = rad2deg(d.yaw(end));
        p = m.drift < 0.03 && abs(d.z(end) - 2.3) < 0.05 && abs(m.yawEnd + 30) < 2;
        msg = sprintf('z %.3f m (want 2.3), heading %.1f deg (want -30), sideways drift %.1f mm', ...
            d.z(end), m.yawEnd, 1000 * m.drift);
    end

    function [p, msg, m] = checkYawRate(d)
        y = rad2deg(unwrap(d.yaw));
        % the target heading itself ramps up and down (yaw_rate_slew), so
        % rebuild it to measure how far the drone is behind it
        slew = find_system(mdl, 'Name', 'yaw_rate_slew');
        a = str2double(get_param(slew{1}, 'RisingSlewLimit'));
        cmd = zoh([0 0; 3 deg2rad(90); 5 0], d.t);
        w = zeros(size(d.t)); ref = zeros(size(d.t));
        for n = 2:numel(d.t)
            dt = d.t(n) - d.t(n - 1);
            w(n) = w(n - 1) + max(-a * dt, min(a * dt, cmd(n) - w(n - 1)));
            ref(n) = ref(n - 1) + w(n) * dt;
        end
        ref = rad2deg(ref);
        k = find(d.t >= 5, 1);
        m.lagAtRelease = ref(k) - y(k);
        m.overshoot = max(y) - ref(end);
        bad = find(abs(y - ref(end)) > 2, 1, 'last');
        m.settle = d.t(min(bad + 1, numel(d.t))) - 5;
        m.drift = hypot(d.x(end), d.y(end));
        p = abs(y(end) - ref(end)) < 2 && m.overshoot < 10 && m.drift < 0.03;
        msg = sprintf(['turned %.1f deg (target %.1f), behind target at release %.1f deg, ' ...
            'overshoot %.1f deg, within 2 deg %.2f s after release, drift %.1f mm'], y(end), ...
            ref(end), m.lagAtRelease, m.overshoot, m.settle, 1000 * m.drift);
    end

% ----------------------------- harness -------------------------------
    function attachHarness()
        srcs = {'v_fwd_cmd', 'v_right_cmd', 'vz_cmd', 'yaw_rate_cmd'};
        for s = 1:numel(srcs)
            cpath = [mdl '/' srcs{s}];
            ph = get_param(cpath, 'PortHandles');
            ln = get_param(ph.Outport, 'Line');
            dst = get_param(ln, 'DstPortHandle');
            delete_line(ln);
            tpath = [mdl '/tst_' srcs{s}];
            pos = get_param(cpath, 'Position');
            add_block('simulink/Sources/From Workspace', tpath, ...
                'Position', pos + [0 -45 0 -45], ...
                'VariableName', ['tst_' srcs{s}], 'Interpolate', 'off', ...
                'OutputAfterFinalValue', 'Holding final value');
            tp = get_param(tpath, 'PortHandles');
            for k = 1:numel(dst)
                add_line(mdl, tp.Outport, dst(k));
            end
            H(end+1) = struct('name', srcs{s}, 'const', cpath, 'tst', tpath, 'dst', dst(:)'); %#ok<AGROW>
        end
    end

    function finish()
        for s = 1:numel(H)
            try
                tp = get_param(H(s).tst, 'PortHandles');
                ln = get_param(tp.Outport, 'Line');
                if ln ~= -1, delete_line(ln); end
                delete_block(H(s).tst);
            catch
            end
            try
                cp = get_param(H(s).const, 'PortHandles');
                for k = 1:numel(H(s).dst)
                    add_line(mdl, cp.Outport, H(s).dst(k));
                end
            catch ME
                fprintf(2, 'flighttest: could not reconnect %s: %s\n', H(s).const, ME.message);
            end
        end
        try
            set_param(mdl, 'SolverType', saved{1}, 'Solver', saved{2}, 'FixedStep', saved{3});
            for s = 4:numel(names)
                set_param(mdl, names{s}, saved{s});
            end
            if ~isempty(explorerSetting)
                set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', explorerSetting);
            end
            if strcmp(dirtyBefore, 'off'), set_param(mdl, 'Dirty', 'off'); end
        catch ME
            fprintf(2, 'flighttest: could not restore settings: %s\n', ME.message);
        end
        evalin('base', 'clear tst_v_fwd_cmd tst_v_right_cmd tst_vz_cmd tst_yaw_rate_cmd');
        if ownDiary, diary('off'); end
    end

end

% ======================= plain helper functions ========================
function v = zoh(bp, t)
% piecewise-constant profile: bp = [time value] rows, sorted by time
v = zeros(size(t));
for k = 1:size(bp, 1)
    v(t >= bp(k, 1)) = bp(k, 2);
end
end

function z = zAt(d, t)
z = d.z(find(d.t >= t, 1));
end

function tt = firstAfter(t, cond, t0)
k = find(cond & t >= t0, 1);
if isempty(k), tt = Inf; else, tt = t(k); end
end

function v = col(v)
v = squeeze(v);
v = v(:);
end

function [yaw, tilt] = getAttitude(j, t)
% yaw (rad, same formula as the model's quatToEuler) and tilt from
% vertical (deg) from the 6-DOF joint quaternion
q = squeeze(j.S.Q.series.values);
if size(q, 2) ~= 4 && size(q, 1) == 4, q = q.'; end
yaw = atan2(2 * (q(:, 1) .* q(:, 4) + q(:, 2) .* q(:, 3)), ...
    1 - 2 * (q(:, 3).^2 + q(:, 4).^2));
tilt = acosd(min(1, max(-1, 1 - 2 * (q(:, 2).^2 + q(:, 3).^2))));
yaw = yaw(:); tilt = tilt(:);
if numel(yaw) ~= numel(t), error('flighttest:log', 'quaternion log length mismatch'); end
end
