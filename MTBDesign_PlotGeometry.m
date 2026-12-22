%% MTB DESIGN - PLOT GEOMETRY ---------------------------------------------
% Purpose:
% Plots the frame geometry points from MTBDesign_FrameGeometry.m as a 2D
% side view: wheels, ground, chainstay and down-tube reference lines, head
% tube, fork and steer axis, with every point in "pts" marked and labeled.
% Optionally overlays the bike at sag.
%
% Usage:
% Run after MTBDesign_FrameGeometry.m (e.g. from MTBDesign_RunFiles.m), or
% on its own -- it runs the geometry first if those variables are missing.
% Coordinates: origin at BB, x forward, y up [mm].
% -------------------------------------------------------------------------


%% Inputs
% Bring in Geometry Data (only if it isn't already in the workspace)
if ~exist('pts', 'var') || ~exist('RPos', 'var')
    run('MTBDesign_FrameGeometry.m');
end

% Options
plotOpt.showSag = true; % overlay the bike at sag
plotOpt.showLabels = true; % label each point with its name and (x, y)


%% Static Geometry
geoStatic = struct( ...
    'R', RPos, 'F', FPos, 'Htop', Htop, 'Hbot', Hbot, 'C', C, ...
    'Cn', C + d * n, ...                      % crown offset point (fork leg starts here)
    'BB', [0; 0], 'groundY', -hBB, 'RR', RR, 'RF', RF, 'u', u);


%% Geometry at Sag
% FrameGeometry rotates the frame by -beta about the BB, which keeps the BB
% at the origin and moves the ground. Shift the sag bike down by dySag so
% both bikes stand on the same ground and the drop in BB height is visible.
dySag = -hBB - (RPosRot(2) - RR); % vertical shift onto the static ground [mm]
sh = @(p) p + [0; dySag];
geoSag = struct( ...
    'R', sh(RPosRot), 'F', sh(FPosRot), ...
    'Htop', sh(rot * Htop), 'Hbot', sh(rot * Hbot), 'C', sh(rot * C), ...
    'Cn', sh(rot * (C + d * n)), 'BB', sh([0; 0]), ...
    'groundY', -hBB, 'RR', RR, 'RF', RF, 'u', rot * u);


%% Plot
figure('Name', 'MTB Frame Geometry'); clf; hold on;
axis equal; grid on; box on;

hStatic = drawBike(geoStatic, [0 0 0], '-', 2);
if plotOpt.showSag
    hSag = drawBike(geoSag, [0.80 0.55 0.10], '--', 1.25);
end

% Points (from FrameGeometry's "pts" list)
% Label offsets [dx dy] in mm, same order as pts; negative dx puts the label
% on the left, negative dy puts it below. Points close together get their
% own offsets so labels don't overlap.
lblOff = [ 12  12;   % BB center
           12  12;   % Rear axle
           12  12;   % Front axle
           12  12;   % Head tube top
           12  12;   % Head tube bottom
           80 -12;   % Fork crown bottom (clear of the fork leg)
           12  12;   % Rear contact patch
          -12  12;   % Front contact patch
           12  12];  % Steer axis @ ground
if size(lblOff, 1) ~= size(pts, 1); lblOff = repmat([12 12], size(pts, 1), 1); end

for k = 1:size(pts, 1)
    p = pts{k, 2};
    plot(p(1), p(2), 'o', 'MarkerSize', 6, 'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'w');
    if plotOpt.showLabels
        hAl = 'left';   if lblOff(k, 1) < 0; hAl = 'right'; end
        vAl = 'bottom'; if lblOff(k, 2) < 0; vAl = 'top';   end
        text(p(1) + lblOff(k, 1), p(2) + lblOff(k, 2), ...
            sprintf('%s\n(%.0f, %.0f)', pts{k, 1}, p(1), p(2)), ...
            'FontSize', 8, 'HorizontalAlignment', hAl, 'VerticalAlignment', vAl);
    end
end

% Axes and Title
xlabel('x [mm] (forward)');
ylabel('y [mm] (up)');
title(sprintf(['Frame geometry  |  HA %.1f%s (sag %.1f%s)  |  WB %.0f mm (sag %.0f)' ...
    '  |  BB height %.0f mm (sag %.0f)'], theta, char(176), thetaSag, char(176), ...
    w, wSag, hBB, hBBSag));
xlim([RPos(1) - RR - 60, FPos(1) + RF + 60]);
ylim([-hBB - 60, Htop(2) + 120]);

if plotOpt.showSag
    legend([hStatic, hSag], {'Static', 'Sag'}, 'Location', 'northwest');
else
    legend(hStatic, {'Static'}, 'Location', 'northwest');
end
hold off;


%% Local Functions -------------------------------------------------------
function h = drawBike(G, col, ls, lw)
% Draws one bike outline from geometry struct G and returns a handle for
% the legend. G fields: R, F, Htop, Hbot, C, Cn, BB, groundY, RR, RF, u.
ang = linspace(0, 2*pi, 240);
grey = 0.55 + 0.45 * col; % lighter shade of the line colour for wheels

% Ground
plot([G.R(1) - G.RR - 60, G.F(1) + G.RF + 60], [G.groundY G.groundY], ...
    ls, 'Color', col, 'LineWidth', 0.75);

% Wheels (loaded radius)
plot(G.R(1) + G.RR * cos(ang), G.R(2) + G.RR * sin(ang), ls, 'Color', grey, 'LineWidth', 1);
plot(G.F(1) + G.RF * cos(ang), G.F(2) + G.RF * sin(ang), ls, 'Color', grey, 'LineWidth', 1);

% Reference lines: BB-rear axle (chainstay) and BB-head tube bottom (down tube)
h = plot([G.BB(1) G.R(1)], [G.BB(2) G.R(2)], ls, 'Color', col, 'LineWidth', lw);
plot([G.BB(1) G.Hbot(1)], [G.BB(2) G.Hbot(2)], ls, 'Color', col, 'LineWidth', lw);

% Head tube, crown and fork leg
plot([G.Htop(1) G.Hbot(1)], [G.Htop(2) G.Hbot(2)], ls, 'Color', col, 'LineWidth', lw + 1.5);
plot([G.Hbot(1) G.C(1) G.Cn(1) G.F(1)], [G.Hbot(2) G.C(2) G.Cn(2) G.F(2)], ...
    ls, 'Color', col, 'LineWidth', lw);

% Steer axis, extended to the ground
t = (G.groundY - G.Htop(2)) / G.u(2);
SA = G.Htop + t * G.u;
plot([G.Htop(1) SA(1)], [G.Htop(2) SA(2)], ':', 'Color', col, 'LineWidth', 1);

% Axles and BB
plot([G.R(1) G.F(1) G.BB(1)], [G.R(2) G.F(2) G.BB(2)], '+', 'Color', col, 'MarkerSize', 10, 'LineWidth', 1.25);
end
