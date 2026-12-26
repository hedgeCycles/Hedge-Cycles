%% Drivetrain
% Given
g = 9.81; % [m/s^2]
riderMass = rider.totalMass;
powerWeightRatio = 3; % Rider sustainable power to weight ratio; scientific study avg [W/kg]
Cr = 0.02; % Rolling resistance on typical MTB trail
theta = 20; % Incline; set to when wheel lift doesn't occur while seated [deg]
omega = 100; % Crank RPMs; industry avg [rpm]
omegac = omega * 2 * pi / 60; % Crank angular velocity [rad/s]
Rw = 0.369; % Wheel radius [m]
vMax = 45 * 1000 / 3600; % 45 kmh industry avg max speed


%% Smallest Cog - Gear 12
N12 = 10; % Smallest possible tooth count; used to provide largest range


%% Chainring
Nc = N12 * vMax / (omegac * Rw);


%% Largest Cog - Gear 1
% Power Balance
riderPower = powerWeightRatio * riderMass; % [W]
vClimb = riderPower / (riderMass * g * (Cr * cosd(theta) + sind(theta)));

% Finding Tooth Number
N1 = Nc * omegac * Rw / vClimb;
