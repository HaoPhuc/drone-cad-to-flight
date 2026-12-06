function upgradeModel()
% UPGRADEMODEL  One-time upgrade of models/fixYawControl.slx so the drone
% can be flown in every direction. Safe to run again (each change is
% skipped if it is already there).
%
%   upgradeModel          (from the project root: addpath tools; upgradeModel)
%
% What it changes in the model:
%   A. x_ref / y_ref were fixed constants (0, 0), so position hold always
%      pulled the drone back home. They become Integrators fed by two new
%      Constant blocks vx_cmd / vy_cmd (m/s). fly.m writes a speed while a
%      key is held; the target position slides and stays where you let go.
%      A rate limiter (vx_slew / vy_slew, +/- 1.5 m/s^2) sits between the
%      command and the integrator so the target speeds up and slows down
%      smoothly instead of stopping dead (which made the drone overshoot
%      ~25 cm and come back when a key was released).
%      The target's acceleration (derivative of the limited speed) is fed
%      forward into the position loop output (ax_ff / ay_ff), so the drone
%      accelerates together with its target instead of lagging and then
%      overshooting when it stops.
%   B. The yaw error (yaw_ref - measured yaw) is wrapped into (-pi, pi]
%      (new block yaw_err_wrap). Before, turning past 180 deg made the
%      error jump by 360 deg and the drone spun back the long way.
%   C. Motor mixer gets the measured roll/pitch angles and raises the
%      collective by 1/sqrt(cos(roll)*cos(pitch)), so tilting to fly
%      sideways no longer costs altitude.
%   D. Yaw gains (PID Controller3 P and yaw damper Gain) are re-tuned by a
%      small sweep: fastest settling with less than 5% overshoot wins; the
%      old gains are kept if nothing beats them.
%
%   F/H (round 2). Every key becomes a RATE command handled in the model:
%      v_fwd_cmd / v_right_cmd (rotated by the target heading in
%      bodyToWorld), vz_cmd (z_ref integrator, 1.3 m start, min 0) and
%      yaw_rate_cmd (yaw_ref integrator), each with an acceleration limit
%      and feedforward; mixer priority thrust > roll/pitch > yaw; combined
%      tilt limited to 35 deg; smoothed acceleration feedforward.
%   G. Gain sweeps for attitude (G2), altitude (G) and yaw (G3).
%
% Then it runs every flighttest check. The model is SAVED ONLY IF ALL
% CHECKS PASS (the model before these changes is in git, commit ccc9a48).
% Everything printed is also written to logs/upgrade_log.txt.

mdl = 'fixYawControl';
% this script lives in tools/; the project root is one folder up
thisDir = fileparts(fileparts(mfilename('fullpath')));
addpath(thisDir);
addpath(fullfile(thisDir, 'tools'));   % flighttest.m
addpath(fullfile(thisDir, 'models'));

logDir = fullfile(thisDir, 'logs');
if ~exist(logDir, 'dir'), mkdir(logDir); end
logFile = fullfile(logDir, 'upgrade_log.txt');
if exist(logFile, 'file'), delete(logFile); end
diary(logFile);
diaryOff = onCleanup(@() diary('off')); %#ok<NASGU>

fprintf('upgradeModel started %s, MATLAB %s\n', char(datetime('now')), version);

try
    if bdIsLoaded(mdl)
        if strcmp(get_param(mdl, 'Dirty'), 'on')
            error('upgrade:dirty', ['%s is open with unsaved changes. Save or ' ...
                'close it (without saving) first, then run upgradeModel again.'], mdl);
        end
    else
        load_system(mdl);
    end
    if getSimulinkBlockHandle([mdl '/Plant']) ~= -1
        fprintf(['The model is already upgraded and tidied into subsystems ' ...
            '(tidyModel). Nothing to do.\nUPGRADE_DONE_OK\n']);
        return;
    end
    mdlFile = get_param(mdl, 'FileName');
    fprintf('Model file: %s\n', mdlFile);

    % (no backup copy: the model before these changes is in git, commit ccc9a48)

    % ---------------- structural changes ----------------
    fprintf('\n===== APPLYING CHANGES =====\n');
    changeA_velocityRefs(mdl);
    changeA2_accelLimit(mdl);
    changeA3_accelFeedforward(mdl);
    changeB_yawWrap(mdl);
    changeC_tiltComp(mdl);
    changeF1_bodyFrameVelocity(mdl);
    changeF2_fasterAccel(mdl);
    changeF3_tiltLimit(mdl);
    changeF4_yawRate(mdl);
    changeF5_climbRate(mdl);
    changeH1_mixerPriority(mdl);
    changeH2_smoothFeedforward(mdl);
    changeH3_climbVelocityFF(mdl);
    changeH4_targetHeading(mdl);
    changeH5_softerLimits(mdl);

    fprintf('\n--- sanity check ---\n');
    okSanity = flighttest({'hover', 'forward', 'yawforward'}, mdl);
    if ~okSanity
        fprintf('Sanity check failed. Model NOT saved. Close it without saving.\n');
        return;
    end

    changeG2_tuneAttitude(mdl);
    changeG_tuneAltitude(mdl);
    changeG3_tuneYaw(mdl);

    % ---------------- full validation ----------------
    fprintf('\n===== FULL VALIDATION =====\n');
    ok = flighttest([], mdl);

    if ok
        for b = {'v_fwd_cmd', 'v_right_cmd', 'vz_cmd', 'yaw_rate_cmd'}
            set_param([mdl '/' b{1}], 'Value', '0');
        end
        set_param([mdl '/pitch_ref'], 'Value', '0');
        set_param([mdl '/roll_ref'], 'Value', '0');
        save_system(mdl);
        fprintf('\nMODEL SAVED: %s\nUPGRADE_DONE_OK\n', mdlFile);
    else
        fprintf(['\nMODEL NOT SAVED because a check failed (see above). ' ...
            'Close the model without saving.\nUPGRADE_DONE_FAIL\n']);
    end
catch ME
    fprintf(2, '\nupgradeModel stopped with an error:\n%s\n', ...
        getReport(ME, 'extended', 'hyperlinks', 'off'));
    fprintf('UPGRADE_DONE_ERROR\n');
end
end

% =====================================================================
function changeA_velocityRefs(mdl)
axesList = {'x', 'y'};
for i = 1:2
    a = axesList{i};
    refBlk = [mdl '/' a '_ref'];
    cmdBlk = [mdl '/v' a '_cmd'];
    if strcmp(get_param(refBlk, 'BlockType'), 'Integrator')
        fprintf('A: %s is already an Integrator, skipped\n', refBlk);
        continue;
    end
    pos = get_param(refBlk, 'Position');
    ph = get_param(refBlk, 'PortHandles');
    ln = get_param(ph.Outport, 'Line');
    dst = get_param(ln, 'DstPortHandle');
    delete_line(ln);
    delete_block(refBlk);
    add_block('simulink/Continuous/Integrator', refBlk, ...
        'Position', pos, 'InitialCondition', '0');
    add_block('simulink/Sources/Constant', cmdBlk, ...
        'Position', pos - [110 0 110 0], 'Value', '0');
    ip = get_param(refBlk, 'PortHandles');
    cp = get_param(cmdBlk, 'PortHandles');
    add_line(mdl, cp.Outport, ip.Inport, 'autorouting', 'on');
    for k = 1:numel(dst)
        add_line(mdl, ip.Outport, dst(k), 'autorouting', 'on');
    end
    fprintf('A: %s is now an Integrator of %s (m/s)\n', refBlk, cmdBlk);
end
end

% =====================================================================
function changeA2_accelLimit(mdl)
accel = '1.5';   % m/s^2, how fast the target position may speed up / slow down
axesList = {'x', 'y'};
for i = 1:2
    a = axesList{i};
    slewBlk = [mdl '/v' a '_slew'];
    if getSimulinkBlockHandle(slewBlk) ~= -1
        fprintf('A2: %s already exists, skipped\n', slewBlk);
        continue;
    end
    cmdBlk = [mdl '/v' a '_cmd'];
    intBlk = [mdl '/' a '_ref'];
    cp = get_param(cmdBlk, 'PortHandles');
    delete_line(get_param(cp.Outport, 'Line'));
    pos = get_param(cmdBlk, 'Position');
    set_param(cmdBlk, 'Position', pos - [70 0 70 0]);
    add_block('simulink/Discontinuities/Rate Limiter', slewBlk, ...
        'Position', pos + [0 0 10 0], 'RisingSlewLimit', accel, ...
        'FallingSlewLimit', ['-' accel]);
    sp = get_param(slewBlk, 'PortHandles');
    ip = get_param(intBlk, 'PortHandles');
    cp = get_param(cmdBlk, 'PortHandles');
    add_line(mdl, cp.Outport, sp.Inport, 'autorouting', 'on');
    add_line(mdl, sp.Outport, ip.Inport, 'autorouting', 'on');
    fprintf('A2: %s limits the target acceleration to %s m/s^2\n', slewBlk, accel);
end
end

% =====================================================================
function changeA3_accelFeedforward(mdl)
axesList = {'x', 'y'};
for i = 1:2
    a = axesList{i};
    ffBlk = [mdl '/a' a '_ff'];
    sumBlk = [mdl '/sum_a' a];
    if getSimulinkBlockHandle(ffBlk) ~= -1
        fprintf('A3: %s already exists, skipped\n', ffBlk);
        continue;
    end
    pidBlk = [mdl '/PID' a];
    slewBlk = [mdl '/v' a '_slew'];
    pp = get_param(pidBlk, 'PortHandles');
    ln = get_param(pp.Outport, 'Line');
    dst = get_param(ln, 'DstPortHandle');     % posToTilt input
    delete_line(ln);
    pos = get_param(pidBlk, 'Position');
    add_block('simulink/Math Operations/Sum', sumBlk, 'Inputs', '++', ...
        'IconShape', 'round', 'Position', [pos(3) + 25, pos(2), pos(3) + 45, pos(2) + 20]);
    add_block('simulink/Continuous/Derivative', ffBlk, ...
        'Position', [pos(1), pos(4) + 25, pos(3), pos(4) + 55]);
    sp = get_param(sumBlk, 'PortHandles');
    fp = get_param(ffBlk, 'PortHandles');
    wp = get_param(slewBlk, 'PortHandles');
    add_line(mdl, pp.Outport, sp.Inport(1), 'autorouting', 'on');
    add_line(mdl, wp.Outport, fp.Inport, 'autorouting', 'on');
    add_line(mdl, fp.Outport, sp.Inport(2), 'autorouting', 'on');
    for k = 1:numel(dst)
        add_line(mdl, sp.Outport, dst(k), 'autorouting', 'on');
    end
    fprintf('A3: target acceleration fed forward into the %s position loop\n', a);
end
end

% =====================================================================
function changeB_yawWrap(mdl)
wrapBlk = [mdl '/yaw_err_wrap'];
if getSimulinkBlockHandle(wrapBlk) ~= -1
    fprintf('B: yaw_err_wrap already exists, skipped\n');
    return;
end
m3 = [mdl '/Minus3'];
ph = get_param(m3, 'PortHandles');
ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle');
delete_line(ln);
pos = get_param(m3, 'Position');
newPos = [pos(3) + 15, pos(2) + 45, pos(3) + 115, pos(4) + 45];
try
    add_block('simulink/User-Defined Functions/Fcn', wrapBlk, ...
        'Position', newPos, 'Expr', 'atan2(sin(u(1)),cos(u(1)))');
catch ME
    fprintf('B: Fcn block unavailable (%s), using a MATLAB Function block\n', ME.message);
    add_block('simulink/User-Defined Functions/MATLAB Function', wrapBlk, 'Position', newPos);
    ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', wrapBlk);
    ch.Script = sprintf(['function y = wrapErr(u)\n%%#codegen\n' ...
        '%% wrap the yaw error into (-pi, pi]\ny = atan2(sin(u), cos(u));\n']);
end
wp = get_param(wrapBlk, 'PortHandles');
add_line(mdl, ph.Outport, wp.Inport(1), 'autorouting', 'on');
for k = 1:numel(dst)
    add_line(mdl, wp.Outport(1), dst(k), 'autorouting', 'on');
end
fprintf('B: yaw error now wrapped into (-pi, pi] before PID Controller3\n');
end

% =====================================================================
function changeC_tiltComp(mdl)
mixPath = [mdl '/MATLAB Function1'];
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', mixPath);
if isempty(ch), error('upgrade:mixer', 'Cannot find mixer chart at %s', mixPath); end
if contains(ch.Script, 'rotX')
    fprintf('C: mixer already has tilt compensation, skipped\n');
    return;
end
ch.Script = strjoin({ ...
    'function [rpm_M1, rpm_M2, rpm_M3, rpm_M4] = MotorMixer(rpm_col, u_roll, u_pitch, u_yaw, rotX, rotY)'
    '%#codegen'
    ''
    '% Tilt compensation: when the drone tilts to move sideways, only'
    '% cos(rotX)*cos(rotY) of the thrust points up. Thrust ~ speed^2, so'
    '% raise the collective speed by 1/sqrt(cos*cos) to keep altitude.'
    '% Clamped at cos*cos >= 0.5 (about 45 deg) so it never runs away.'
    'c = cos(rotX) * cos(rotY);'
    'c = max(c, 0.5);'
    'col = rpm_col / sqrt(c);'
    ''
    'rpm_M1 = col + u_roll + u_pitch + u_yaw;'
    'rpm_M2 = col - u_roll + u_pitch - u_yaw;'
    'rpm_M3 = col + u_roll - u_pitch - u_yaw;'
    'rpm_M4 = col - u_roll - u_pitch + u_yaw;'
    ''
    '% Thrust compensation: thrust ~ speed^2, so any differential'
    '% command raises sum(speed^2) and bumps altitude. Rescale all'
    '% four speeds so the sum of squares stays at the collective'
    '% value; total thrust is then independent of roll/pitch/yaw.'
    'w = [rpm_M1, rpm_M2, rpm_M3, rpm_M4];'
    's = w(1)^2 + w(2)^2 + w(3)^2 + w(4)^2;'
    'if s > 1e-9 && col > 0'
    '    w = w * 2 * col / sqrt(s);'
    'end'
    'rpm_M1 = w(1);'
    'rpm_M2 = w(2);'
    'rpm_M3 = w(3);'
    'rpm_M4 = w(4);'
    'end'}, newline);

% make sure the two new inputs exist as data (normally created from the
% function signature automatically)
for nm = {'rotX', 'rotY'}
    d = ch.find('-isa', 'Stateflow.Data', 'Name', nm{1});
    if isempty(d)
        d = Stateflow.Data(ch);
        d.Name = nm{1};
        d.Scope = 'Input';
    end
end
dX = ch.find('-isa', 'Stateflow.Data', 'Name', 'rotX');
dY = ch.find('-isa', 'Stateflow.Data', 'Name', 'rotY');

mix = get_param(mixPath, 'PortHandles');
src = get_param([mdl '/MATLAB Function'], 'PortHandles');   % quatToEuler
fprintf('C: mixer now has %d inputs (rotX -> port %d, rotY -> port %d)\n', ...
    numel(mix.Inport), dX.Port, dY.Port);
add_line(mdl, src.Outport(1), mix.Inport(dX.Port), 'autorouting', 'on');
add_line(mdl, src.Outport(2), mix.Inport(dY.Port), 'autorouting', 'on');
fprintf('C: rotX/rotY wired into the mixer, tilt compensation on\n');
end

% =====================================================================
% STAGE F (6 Dec, round 2): every key becomes a RATE command handled in
% the model, so the drone reacts at once and nothing lags behind a
% stepped reference.
% =====================================================================
function changeF1_bodyFrameVelocity(mdl)
% vx_cmd / vy_cmd (world) -> v_fwd_cmd / v_right_cmd (body), rotated by
% the MEASURED heading inside the model (block bodyToWorld). Moving while
% turning then follows the real nose, and fly needs no heading math.
if getSimulinkBlockHandle([mdl '/v_fwd_cmd']) ~= -1
    fprintf('F1: body-frame velocity already there, skipped\n');
    return;
end
pos = get_param([mdl '/vx_cmd'], 'Position');
for b = {'vx_cmd', 'vy_cmd'}
    ph = get_param([mdl '/' b{1}], 'PortHandles');
    delete_line(get_param(ph.Outport, 'Line'));
    delete_block([mdl '/' b{1}]);
end
add_block('simulink/Sources/Constant', [mdl '/v_fwd_cmd'], 'Value', '0', ...
    'Position', pos + [-220 -40 -220 -40]);
add_block('simulink/Sources/Constant', [mdl '/v_right_cmd'], 'Value', '0', ...
    'Position', pos + [-220 20 -220 20]);
b2w = [mdl '/bodyToWorld'];
add_block('simulink/User-Defined Functions/MATLAB Function', b2w, ...
    'Position', [pos(1) - 130, pos(2) - 50, pos(1) - 40, pos(4) + 50]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b2w);
ch.Script = strjoin({ ...
    'function [vx, vy] = bodyToWorld(v_fwd, v_right, psi)'
    '%#codegen'
    '% Speed command along / across the nose -> world x / y, using the'
    '% MEASURED yaw psi. Nose = body +y, right = body +x.'
    'vx = v_right * cos(psi) - v_fwd * sin(psi);'
    'vy = v_right * sin(psi) + v_fwd * cos(psi);'
    'end'}, newline);
bp = get_param(b2w, 'PortHandles');
f = get_param([mdl '/v_fwd_cmd'], 'PortHandles');
r = get_param([mdl '/v_right_cmd'], 'PortHandles');
q = get_param([mdl '/MATLAB Function'], 'PortHandles');   % quatToEuler, out 3 = rotZ
add_line(mdl, f.Outport, bp.Inport(1), 'autorouting', 'on');
add_line(mdl, r.Outport, bp.Inport(2), 'autorouting', 'on');
add_line(mdl, q.Outport(3), bp.Inport(3), 'autorouting', 'on');
sx = get_param([mdl '/vx_slew'], 'PortHandles');
sy = get_param([mdl '/vy_slew'], 'PortHandles');
add_line(mdl, bp.Outport(1), sx.Inport, 'autorouting', 'on');
add_line(mdl, bp.Outport(2), sy.Inport, 'autorouting', 'on');
fprintf('F1: v_fwd_cmd / v_right_cmd -> bodyToWorld(measured yaw) -> vx/vy_slew\n');
end

function changeF2_fasterAccel(mdl)
accel = '5';   % m/s^2 (about 27 deg of tilt), real camera drones are similar
for b = {'vx_slew', 'vy_slew'}
    set_param([mdl '/' b{1}], 'RisingSlewLimit', accel, 'FallingSlewLimit', ['-' accel]);
end
fprintf('F2: horizontal target acceleration limit = %s m/s^2\n', accel);
end

function changeF3_tiltLimit(mdl)
% exact atan instead of the small-angle a/g, and a hard 35 deg limit
% (DJI Mavic 3 sport-mode max pitch)
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/posToTilt']);
if contains(ch.Script, 'maxTilt')
    fprintf('F3: posToTilt already limited, skipped\n');
    return;
end
ch.Script = strjoin({ ...
    'function [rotX_add, rotY_add] = posToTilt(ax_cmd, ay_cmd, psi)'
    '%#codegen'
    '% Desired horizontal acceleration (world, m/s^2) -> roll/pitch'
    '% reference offsets, compensated for the current yaw psi. Uses the'
    '% exact atan (not the small-angle a/g) and limits each tilt to 35 deg.'
    'g = 9.81;'
    'maxTilt = 35 * pi / 180;'
    'cp = cos(psi); sp = sin(psi);'
    'rotY_add = atan((ax_cmd*cp + ay_cmd*sp)/g);   % roll-loop axis (rotY)'
    'rotX_add = atan((ax_cmd*sp - ay_cmd*cp)/g);   % pitch-loop axis (rotX)'
    'rotY_add = min(max(rotY_add, -maxTilt), maxTilt);'
    'rotX_add = min(max(rotX_add, -maxTilt), maxTilt);'
    'end'}, newline);
fprintf('F3: posToTilt uses atan and limits tilt to 35 deg\n');
end

function changeF4_yawRate(mdl)
% yaw_ref Constant -> Integrator of yaw_rate_cmd (rad/s) through a rate
% limiter; the commanded rate is also fed forward through the yaw damper
% gain, so the damper no longer brakes a commanded turn (that braking was
% the ~0.5 s yaw lag).
if getSimulinkBlockHandle([mdl '/yaw_rate_cmd']) ~= -1
    fprintf('F4: yaw rate command already there, skipped\n');
    return;
end
yb = [mdl '/yaw_ref'];
pos = get_param(yb, 'Position');
ph = get_param(yb, 'PortHandles');
ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle');
delete_line(ln);
delete_block(yb);
add_block('simulink/Sources/Constant', [mdl '/yaw_rate_cmd'], 'Value', '0', ...
    'Position', pos - [220 0 220 0]);
add_block('simulink/Discontinuities/Rate Limiter', [mdl '/yaw_rate_slew'], ...
    'RisingSlewLimit', '10', 'FallingSlewLimit', '-10', ...
    'Position', pos - [120 0 110 0]);
add_block('simulink/Continuous/Integrator', yb, 'InitialCondition', '0', 'Position', pos);
G = get_param([mdl '/Gain'], 'Gain');
add_block('simulink/Math Operations/Gain', [mdl '/yaw_rate_ff'], 'Gain', G, ...
    'Position', pos + [0 60 0 60]);
c = get_param([mdl '/yaw_rate_cmd'], 'PortHandles');
sl = get_param([mdl '/yaw_rate_slew'], 'PortHandles');
it = get_param(yb, 'PortHandles');
ff = get_param([mdl '/yaw_rate_ff'], 'PortHandles');
add_line(mdl, c.Outport, sl.Inport, 'autorouting', 'on');
add_line(mdl, sl.Outport, it.Inport, 'autorouting', 'on');
for k = 1:numel(dst), add_line(mdl, it.Outport, dst(k), 'autorouting', 'on'); end
add_line(mdl, sl.Outport, ff.Inport, 'autorouting', 'on');
set_param([mdl '/Sum'], 'Inputs', '|+-+');
sp = get_param([mdl '/Sum'], 'PortHandles');
add_line(mdl, ff.Outport, sp.Inport(3), 'autorouting', 'on');
fprintf('F4: yaw_rate_cmd -> yaw_rate_slew -> yaw_ref integrator, rate feedforward gain %s\n', G);
end

function changeF5_climbRate(mdl)
% z_ref Constant -> Integrator of vz_cmd (m/s) through a rate limiter,
% starting at 1.3 m and never below 0. The target vertical acceleration is
% fed forward as extra rpm: thrust ~ rpm^2, so a small extra a needs
% d_rpm ~ rpm_hover * a / (2 g) = 4000 / 19.6 ~ 204 rpm per m/s^2.
if getSimulinkBlockHandle([mdl '/vz_cmd']) ~= -1
    fprintf('F5: climb rate command already there, skipped\n');
    return;
end
zb = [mdl '/z_ref'];
pos = get_param(zb, 'Position');
ph = get_param(zb, 'PortHandles');
ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle');
delete_line(ln);
delete_block(zb);
add_block('simulink/Sources/Constant', [mdl '/vz_cmd'], 'Value', '0', ...
    'Position', pos - [220 0 220 0]);
add_block('simulink/Discontinuities/Rate Limiter', [mdl '/vz_slew'], ...
    'RisingSlewLimit', '8', 'FallingSlewLimit', '-8', 'Position', pos - [120 0 110 0]);
add_block('simulink/Continuous/Integrator', zb, 'InitialCondition', '1.3', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', '100', 'LowerSaturationLimit', '0', ...
    'Position', pos);
add_block('simulink/Continuous/Derivative', [mdl '/az_ff'], 'Position', pos + [0 60 0 60]);
add_block('simulink/Math Operations/Gain', [mdl '/az_ff_gain'], 'Gain', '204', ...
    'Position', pos + [60 60 90 60]);
c = get_param([mdl '/vz_cmd'], 'PortHandles');
sl = get_param([mdl '/vz_slew'], 'PortHandles');
it = get_param(zb, 'PortHandles');
d = get_param([mdl '/az_ff'], 'PortHandles');
g = get_param([mdl '/az_ff_gain'], 'PortHandles');
add_line(mdl, c.Outport, sl.Inport, 'autorouting', 'on');
add_line(mdl, sl.Outport, it.Inport, 'autorouting', 'on');
for k = 1:numel(dst), add_line(mdl, it.Outport, dst(k), 'autorouting', 'on'); end
add_line(mdl, sl.Outport, d.Inport, 'autorouting', 'on');
add_line(mdl, d.Outport, g.Inport, 'autorouting', 'on');
set_param([mdl '/Sum1'], 'Inputs', '|+++');
sp = get_param([mdl '/Sum1'], 'PortHandles');
add_line(mdl, g.Outport, sp.Inport(3), 'autorouting', 'on');
fprintf('F5: vz_cmd -> vz_slew -> z_ref integrator (starts 1.3 m, min 0), accel feedforward on\n');
end

% =====================================================================
% STAGE H: keep the motors inside their range and smooth the feedforward
% =====================================================================
function changeH1_mixerPriority(mdl)
% Big yaw or tilt commands used to drive two motors to 0 rpm: thrust
% collapsed and the drone flipped or drifted. Like a real flight
% controller, the mixer now gives priority thrust > roll/pitch > yaw and
% keeps every motor at >= 10% of the collective.
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/MATLAB Function1']);
if contains(ch.Script, 'yawMax')
    fprintf('H1: mixer priority already there, skipped\n');
    return;
end
ch.Script = strjoin({ ...
    'function [rpm_M1, rpm_M2, rpm_M3, rpm_M4] = MotorMixer(rpm_col, u_roll, u_pitch, u_yaw, rotX, rotY)'
    '%#codegen'
    ''
    '% Tilt compensation: only cos(rotX)*cos(rotY) of the thrust points up.'
    '% Thrust ~ speed^2, so raise the collective by 1/sqrt(cos*cos).'
    'c = max(cos(rotX) * cos(rotY), 0.5);'
    'col = rpm_col / sqrt(c);'
    ''
    '% Priority thrust > roll/pitch > yaw: roll+pitch may use at most 80%'
    '% of the collective, yaw gets what is left of 90%, so no motor drops'
    '% below 10% of the collective (stopped motors = lost thrust = crash).'
    'ur = u_roll; up = u_pitch; uy = u_yaw;'
    'lim = 0.9 * abs(col);'
    'rp = abs(ur) + abs(up);'
    'if rp > 0.8 * abs(col) && rp > 0'
    '    k = 0.8 * abs(col) / rp;'
    '    ur = ur * k; up = up * k;'
    '    rp = 0.8 * abs(col);'
    'end'
    'yawMax = max(lim - rp, 0);'
    'uy = min(max(uy, -yawMax), yawMax);'
    ''
    'rpm_M1 = col + ur + up + uy;'
    'rpm_M2 = col - ur + up - uy;'
    'rpm_M3 = col + ur - up - uy;'
    'rpm_M4 = col - ur - up + uy;'
    ''
    '% Thrust compensation: rescale so sum(speed^2) stays 4*col^2; total'
    '% thrust is then independent of roll/pitch/yaw commands.'
    'w = [rpm_M1, rpm_M2, rpm_M3, rpm_M4];'
    's = w(1)^2 + w(2)^2 + w(3)^2 + w(4)^2;'
    'if s > 1e-9 && col > 0'
    '    w = w * 2 * col / sqrt(s);'
    'end'
    'rpm_M1 = w(1);'
    'rpm_M2 = w(2);'
    'rpm_M3 = w(3);'
    'rpm_M4 = w(4);'
    'end'}, newline);
fprintf('H1: mixer priority thrust > roll/pitch > yaw, motors kept >= 10%%\n');
end

function changeH2_smoothFeedforward(mdl)
% The acceleration feedforward stepped instantly when a key was pressed,
% kicking the attitude loops. Replace each pure Derivative by a smoothed
% derivative s/(0.15 s + 1).
for b = {'ax_ff', 'ay_ff', 'az_ff'}
    p = [mdl '/' b{1}];
    if strcmp(get_param(p, 'BlockType'), 'TransferFcn')
        fprintf('H2: %s already smoothed, skipped\n', b{1});
        continue;
    end
    ph = get_param(p, 'PortHandles');
    lin = get_param(ph.Inport, 'Line');
    src = get_param(lin, 'SrcPortHandle');
    lout = get_param(ph.Outport, 'Line');
    dst = get_param(lout, 'DstPortHandle');
    pos = get_param(p, 'Position');
    delete_line(lin); delete_line(lout); delete_block(p);
    add_block('simulink/Continuous/Transfer Fcn', p, 'Numerator', '[1 0]', ...
        'Denominator', '[0.15 1]', 'Position', pos);
    np = get_param(p, 'PortHandles');
    add_line(mdl, src, np.Inport, 'autorouting', 'on');
    for k = 1:numel(dst), add_line(mdl, np.Outport, dst(k), 'autorouting', 'on'); end
    fprintf('H2: %s is now a smoothed derivative s/(0.15s+1)\n', b{1});
end
set_param([mdl '/yaw_rate_slew'], 'RisingSlewLimit', '5', 'FallingSlewLimit', '-5');
end

function changeH3_climbVelocityFF(mdl)
% The altitude PID differentiates only the measurement (c = 0), so during
% a commanded climb its D term brakes at D * climb rate. Feed the target
% climb rate forward with the same gain D: the D term then acts on the
% velocity ERROR (like c = 1) without c = 1's startup kick.
if getSimulinkBlockHandle([mdl '/vz_ff_gain']) ~= -1
    fprintf('H3: climb-rate feedforward already there, skipped\n');
    return;
end
D = get_param([mdl '/PID Controller (2DOF)'], 'D');
pos = get_param([mdl '/az_ff_gain'], 'Position');
add_block('simulink/Math Operations/Gain', [mdl '/vz_ff_gain'], 'Gain', D, ...
    'Position', pos + [0 50 0 50]);
set_param([mdl '/Sum1'], 'Inputs', '|++++');
sl = get_param([mdl '/vz_slew'], 'PortHandles');
g = get_param([mdl '/vz_ff_gain'], 'PortHandles');
sp = get_param([mdl '/Sum1'], 'PortHandles');
add_line(mdl, sl.Outport, g.Inport, 'autorouting', 'on');
add_line(mdl, g.Outport, sp.Inport(4), 'autorouting', 'on');
fprintf('H3: climb-rate feedforward gain = altitude D (%s)\n', D);
end

function changeH4_targetHeading(mdl)
% bodyToWorld used the MEASURED yaw: a 1-2 deg heading wobble during hard
% acceleration bent a 90 m sprint 2 m sideways. Use the TARGET heading
% (yaw_ref integrator) instead: "forward" follows where you steer.
b2w = [mdl '/bodyToWorld'];
bp = get_param(b2w, 'PortHandles');
ln = get_param(bp.Inport(3), 'Line');
src = get_param(ln, 'SrcBlockHandle');
if strcmp(get_param(src, 'Name'), 'yaw_ref')
    fprintf('H4: bodyToWorld already uses yaw_ref, skipped\n');
    return;
end
delete_line(ln);
yp = get_param([mdl '/yaw_ref'], 'PortHandles');
add_line(mdl, yp.Outport, bp.Inport(3), 'autorouting', 'on');
fprintf('H4: bodyToWorld now uses the target heading (yaw_ref)\n');
end

function changeH5_softerLimits(mdl)
set_param([mdl '/vz_slew'], 'RisingSlewLimit', '4', 'FallingSlewLimit', '-4');
% measured yaw authority of this airframe is ~1.2 rad/s^2; asking for more
% saturates the motors and the yaw overshoots by ~80 deg
set_param([mdl '/yaw_rate_slew'], 'RisingSlewLimit', '1.2', 'FallingSlewLimit', '-1.2');
fprintf('H5: vertical accel limit 4 m/s^2, yaw accel limit 1.2 rad/s^2\n');
% combined tilt limit (per-axis limits allowed ~45 deg on diagonals/turns)
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/posToTilt']);
if ~contains(ch.Script, 'hypot')
    ch.Script = strjoin({ ...
        'function [rotX_add, rotY_add] = posToTilt(ax_cmd, ay_cmd, psi)'
        '%#codegen'
        '% Desired horizontal acceleration (world, m/s^2) -> roll/pitch'
        '% reference offsets, compensated for the current yaw psi. Exact atan,'
        '% and the COMBINED tilt is limited to 35 deg (DJI sport-mode max).'
        'g = 9.81;'
        'maxTilt = 35 * pi / 180;'
        'cp = cos(psi); sp = sin(psi);'
        'rotY_add = atan((ax_cmd*cp + ay_cmd*sp)/g);   % roll-loop axis (rotY)'
        'rotX_add = atan((ax_cmd*sp - ay_cmd*cp)/g);   % pitch-loop axis (rotX)'
        'tilt = hypot(rotX_add, rotY_add);'
        'if tilt > maxTilt'
        '    rotX_add = rotX_add * maxTilt / tilt;'
        '    rotY_add = rotY_add * maxTilt / tilt;'
        'end'
        'end'}, newline);
    fprintf('H5: posToTilt limits the combined tilt to 35 deg\n');
end
end

% =====================================================================
function changeG2_tuneAttitude(mdl)
% Roll/pitch loops (PID Controller1 = rotY, PID Controller2 = rotX, same
% gains). Linearised: theta'' ~ 0.08 * u, so P 300 / D 100 is only about
% 5 rad/s -- too slow for fast tilt changes (sprint tilted to 56 deg with
% a 35 deg reference). Sweep on the 'sprint' check: lowest max tilt with
% the end position on target.
b1 = [mdl '/PID Controller1']; b2 = [mdl '/PID Controller2'];
P0 = str2double(get_param(b1, 'P')); D0 = str2double(get_param(b1, 'D'));
fprintf('\n===== G2: attitude gain sweep (current P %g, D %g) =====\n', P0, D0);
cands = [P0 D0];
for P = [800 1500 2500]
    for D = [150 250 400]
        cands(end+1, :) = [P D]; %#ok<AGROW>
    end
end
best = 1; bestScore = Inf;
for i = 1:size(cands, 1)
    set_param(b1, 'P', num2str(cands(i, 1)), 'D', num2str(cands(i, 2)));
    set_param(b2, 'P', num2str(cands(i, 1)), 'D', num2str(cands(i, 2)));
    [~, r] = flighttest({'sprint'}, mdl, true);
    m = r(1).m;
    if isfield(m, 'maxTilt')
        fprintf('  P %5g D %4g : max tilt %4.1f deg, end err %5.2f m, alt dip %4.0f mm\n', ...
            cands(i, :), m.maxTilt, m.err, 1000 * m.zdip);
        score = m.maxTilt + 10 * m.err;
        if score < bestScore, best = i; bestScore = score; end
    else
        fprintf('  P %5g D %4g : %s\n', cands(i, :), r(1).msg);
    end
end
set_param(b1, 'P', num2str(cands(best, 1)), 'D', num2str(cands(best, 2)));
set_param(b2, 'P', num2str(cands(best, 1)), 'D', num2str(cands(best, 2)));
fprintf('G2: chosen attitude gains P %g, D %g\n', cands(best, :));
end

% =====================================================================
function changeG_tuneAltitude(mdl)
% Sweep the altitude PID (PID Controller (2DOF)) on the 'climb' check:
% fastest settling after the key is released, overshoot under 5 cm.
pidBlk = [mdl '/PID Controller (2DOF)'];
P0 = str2double(get_param(pidBlk, 'P'));
I0 = str2double(get_param(pidBlk, 'I'));
D0 = str2double(get_param(pidBlk, 'D'));
c0 = str2double(get_param(pidBlk, 'c'));
fprintf('\n===== G: altitude gain sweep (current P %g, I %g, D %g, c %g) =====\n', P0, I0, D0, c0);
% Linearised: z'' ~ (2 g / 4000 rpm) * u = 0.0049 * u, so P ~ wn^2/0.0049
% and D ~ 2*zeta*wn/0.0049. Grid around wn 2..3.5 rad/s, zeta 0.7..1.
cands = [P0 I0 D0 c0];
for P = [1300 2000 2500 3500]
    for D = [900 1400 2000]
        for I = [5]
            cands(end+1, :) = [P I D 0]; %#ok<AGROW>
        end
    end
end
best = 1; bestScore = Inf;
for i = 1:size(cands, 1)
    set_param(pidBlk, 'P', num2str(cands(i, 1)), 'I', num2str(cands(i, 2)), ...
        'D', num2str(cands(i, 3)), 'c', num2str(cands(i, 4)));
    set_param([mdl '/vz_ff_gain'], 'Gain', num2str(cands(i, 3)));
    [~, r] = flighttest({'climb'}, mdl, true);
    m = r(1).m;
    if isfield(m, 'settle')
        fprintf('  P %5g I %4g D %5g c %g : overshoot %4.0f mm, settle %5.2f s, end err %4.0f mm\n', ...
            cands(i, :), 1000 * m.overshoot, m.settle, 1000 * m.err);
        score = m.settle;
        if m.overshoot > 0.05 || m.err > 0.03, score = Inf; end
        if score < bestScore, best = i; bestScore = score; end
    else
        fprintf('  P %5g I %4g D %5g c %g : %s\n', cands(i, :), r(1).msg);
    end
end
set_param(pidBlk, 'P', num2str(cands(best, 1)), 'I', num2str(cands(best, 2)), ...
    'D', num2str(cands(best, 3)), 'c', num2str(cands(best, 4)));
set_param([mdl '/vz_ff_gain'], 'Gain', num2str(cands(best, 3)));
fprintf('G: chosen altitude gains P %g, I %g, D %g, c %g\n', cands(best, :));
end

% =====================================================================
function changeG3_tuneYaw(mdl)
% Yaw with the new rate command: sweep yaw P, damper (= rate feedforward
% gain) and the yaw acceleration limit on the 'yawrate' check. Prefer
% overshoot < 5 deg, then the fastest settling after release.
pidBlk = [mdl '/PID Controller3']; dampBlk = [mdl '/Gain'];
ffBlk = [mdl '/yaw_rate_ff']; slewBlk = [mdl '/yaw_rate_slew'];
cands = [str2double(get_param(pidBlk, 'P')), str2double(get_param(dampBlk, 'Gain')), ...
    str2double(get_param(slewBlk, 'RisingSlewLimit'))];
for P = [14000 20000]
    for G = [7400 10000 14000]
        for a = [0.9 1.2]
            cands(end+1, :) = [P G a]; %#ok<AGROW>
        end
    end
end
fprintf('\n===== G3: yaw sweep (P, damper, yaw accel limit) =====\n');
best = 1; bestScore = Inf;
for i = 1:size(cands, 1)
    set_param(pidBlk, 'P', num2str(cands(i, 1)));
    set_param(dampBlk, 'Gain', num2str(cands(i, 2)));
    set_param(ffBlk, 'Gain', num2str(cands(i, 2)));
    set_param(slewBlk, 'RisingSlewLimit', num2str(cands(i, 3)), ...
        'FallingSlewLimit', num2str(-cands(i, 3)));
    [~, r] = flighttest({'yawrate'}, mdl, true);
    m = r(1).m;
    if isfield(m, 'overshoot')
        fprintf('  P %5g damper %5g accel %.1f : behind target %4.1f deg, overshoot %4.1f deg, settle %.2f s\n', ...
            cands(i, :), m.lagAtRelease, m.overshoot, m.settle);
        score = m.settle + (m.overshoot > 5) * 100 + m.overshoot;
        if score < bestScore, best = i; bestScore = score; end
    else
        fprintf('  P %5g damper %5g accel %.1f : %s\n', cands(i, :), r(1).msg);
    end
end
set_param(pidBlk, 'P', num2str(cands(best, 1)));
set_param(dampBlk, 'Gain', num2str(cands(best, 2)));
set_param(ffBlk, 'Gain', num2str(cands(best, 2)));
set_param(slewBlk, 'RisingSlewLimit', num2str(cands(best, 3)), ...
    'FallingSlewLimit', num2str(-cands(best, 3)));
fprintf('G3: chosen yaw P %g, damper %g, yaw accel limit %.1f rad/s^2\n', cands(best, :));
end
