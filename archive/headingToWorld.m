function [vx, vy] = headingToWorld(vFwd, vRight, psi)
% HEADINGTOWORLD  Turn a "forward / right" speed into world-frame vx, vy.
%
%   [vx, vy] = headingToWorld(vFwd, vRight, psi)
%
% The drone's nose is its body +y axis and its right side is body +x
% (that is where the 'front left/right' and 'back left/right' prop frames
% sit in the model). psi is the yaw angle in rad (positive = turned left,
% counter-clockwise seen from above, same as the model's rotZ).
%
% Used by fly.m (keyboard) and flighttest.m (scripted checks) so both use
% exactly the same mapping. Works element-wise on arrays.

vx = vRight .* cos(psi) - vFwd .* sin(psi);
vy = vRight .* sin(psi) + vFwd .* cos(psi);
end
