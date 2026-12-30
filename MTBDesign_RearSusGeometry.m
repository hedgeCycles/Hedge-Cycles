%% Housekeeping
%clc;


%% Given / Requirements
AS = 1.2; % anti-squat = 120%
AR = 0.7; % anti-rise = 70%
h = CG(2) + hBBSag; % height above contact patch
p = 12.7; % standard chain pitch [mm]
CR = [RPosRot(1),-hBBSag]; % rear contact patch location
sag = 0.3; % 30%

% Shock [mm]
Ls = 185;
LsComp = Ls - shockTravel;
LsSag = Ls - sag * shockTravel;
prog = 0.2; % progression; how much LR decreases throughout rocker rotation


%% Upper Chain Line
% Finding Sprocket Radii
rc = p / (2 * sin(pi / Nc)); % chainring radius
r1 = p / (2 * sin(pi / N1)); % largest cog radius

% Finding Chain Tangent Points
beta = 180 + atand(RPosRot(2) / RPosRot(1)); % angle from BB to rear axle
RMag = norm(RPosRot); % distance to rear axle from BB
gamma = acosd((rc - r1) / RMag); % angle from rear axle to chain tangent
n = [cosd(beta - gamma),sind(beta - gamma)]; % unit vector to chain tangent
Tc = rc * n; % chainring tangent point
T1 = r1 * n + RPosRot'; % largest cog tangent point

% Finding Upper Chain Line Slope
mch = (T1(2) - Tc(2)) / (T1(1) - Tc(1));


%% Finding IC
% Find Anti-Squat Angle
thetaAS = atand(AS * h / wSag); % deg
slopeASLine = tand(thetaAS);

% Find Anti-Rise Angle
thetaAR = atand(AR * h / wSag); % deg
slopeARLine = tand(thetaAR);

% Finding Point P - Upper Chain Line Point
xp = (CR(2) - Tc(2) + mch * Tc(1) - slopeASLine * CR(1)) / (mch - slopeASLine);
yp = Tc(2) + mch * (xp - Tc(1));
P = [xp,yp];

% Rear Axle to Point P Line - Along This Line Lay the IC
mRAP = (yp - RPosRot(2)) / (xp - RPosRot(1));

% Finding IC
xIC = (RPosRot(2) - CR(2) + slopeARLine * CR(1) - mRAP * RPosRot(1)) / (slopeARLine - mRAP);
yIC = CR(2) + slopeARLine * (xIC - CR(1));
IC = [xIC,yIC];


%% Chainstay
% x- and y-coordinates of SSRA or Horst pivot (seat stay to rear axle)
hardwareClearance = 20; % [mm]; to be changed based on hardware selection
xSSRA = RPosRot(1) + hardwareClearance;
ySSRA = RPosRot(2);
SSRA = [xSSRA,ySSRA];

% x- and y-coordinate of CSBB (chain stay to bottom bracket)
[xCSBB,yCSBB] = polyxpoly([xSSRA xIC],[ySSRA yIC],[0 seatTubeSagx],[0 seatTubeSagy]);
CSBB = [xCSBB,yCSBB];


%% Rocker
run("MTBDesign_RockerIteration.m");


%% Rear Suspension at Top-Out (Unsagged)
% Solve the chosen linkage at full shock extension, in the sag frame
rot2D = @(t) [cos(t) -sin(t); sin(t) cos(t)];
RSTs = RSTChosen(:)'; % rocker - seat tube pivot (frame-fixed)
SSRs = SSRChosen(:)'; % seat stay - rocker pivot at sag
RSs = RSChosen(:)'; % rocker - shock pivot at sag
SBBs = SBBChosen(:)'; % shock - frame pivot (frame-fixed)
CSBBs = CSBB(:)'; % main pivot (frame-fixed)
CSSSs = CSSSsag(:)'; % Horst pivot at sag
As = RPosRot(:)'; % rear axle at sag

% Fixed link lengths and sag angles
Lrs = norm(RSs - RSTs);
Lcs = norm(CSSSs - CSBBs);
Lss = norm(SSRs - CSSSs);
psi0 = atan2(RSs(2) - RSTs(2), RSs(1) - RSTs(1));
phi0 = atan2(SSRs(2) - CSSSs(2), SSRs(1) - CSSSs(1));
axleOffset = As - CSSSs;

% Shock eye at full extension
[P1,P2] = circleIntersect(RSTs,Lrs,SBBs,Ls);
if norm(P1 - RSs) < norm(P2 - RSs), RSTop = P1; else, RSTop = P2; end

% Rocker rotation and seat stay - rocker pivot
psiTop = atan2(RSTop(2) - RSTs(2), RSTop(1) - RSTs(1)) - psi0;
SSRTop = RSTs + (rot2D(psiTop) * (SSRs - RSTs)')';

% Horst pivot
[P1,P2] = circleIntersect(CSBBs,Lcs,SSRTop,Lss);
if norm(P1 - CSSSs) < norm(P2 - CSSSs), CSSSTop = P1; else, CSSSTop = P2; end

% Rear axle
phiTop = atan2(SSRTop(2) - CSSSTop(2), SSRTop(1) - CSSSTop(1)) - phi0;
ATop = CSSSTop + (rot2D(phiTop) * axleOffset')';

% Convert from sag frame to frame coordinates (undo the sag pitch)
toFrame = @(pt) (rot' * pt(:))';
RSTFrame = toFrame(RSTs);
SBBFrame = toFrame(SBBs);
CSBBFrame = toFrame(CSBBs);
RSFrame = toFrame(RSTop);
SSRFrame = toFrame(SSRTop);
CSSSFrame = toFrame(CSSSTop);
AFrame = toFrame(ATop);

fprintf("\nTop-out rear axle from linkage: (%.1f, %.1f) mm\n", AFrame);
fprintf("Top-out rear axle from FrameGeometry (RPos): (%.1f, %.1f) mm\n", RPos);


%% Local Functions
function [P1,P2] = circleIntersect(C1,r1,C2,r2)
v = C2 - C1;
d = norm(v);
if d > r1 + r2 || d < abs(r1 - r2)
    P1 = [NaN NaN]; P2 = [NaN NaN];
    return;
end
a = (r1^2 - r2^2 + d^2) / (2 * d);
h = sqrt(r1^2 - a^2);
P0 = C1 + a * v / d;
nrm = [-v(2), v(1)] / d;
P1 = P0 + h * nrm;
P2 = P0 - h * nrm;
end