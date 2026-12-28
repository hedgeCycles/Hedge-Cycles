%% Housekeeping
clc;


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
% Find Seat Stay Angular Rotation
deltaSWheel = dR;
deltaPhiSS = atand(deltaSWheel / (xIC - RPosRot(1)));

% Find Rocker Angular Rotation based on Seat Stay
deltaPsiR = acosd(1 - prog);

% Choose Location of Rocker Pivot on Seat Tube
%mSeatTube = (seatTubeSagy - BB(2)) / (seatTubeSagx - BB(1));
rockerPivot = 0.6 * [seatTubeSagx,seatTubeSagy];

% Seat Stay - Rocker Pivot
RSTToICMag = norm(rockerPivot - IC);
rockerArm1Length = RSTToICMag / (deltaPsiR / deltaPhiSS - 1);
RSTICUnitVec = (rockerPivot - IC) / RSTToICMag;
SSR = rockerPivot + rockerArm1Length * RSTICUnitVec

% Shock - Rocker Pivot
