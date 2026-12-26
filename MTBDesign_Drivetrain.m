%% Drivetrain
% Given
g = 9.81; % [m/s^2]
mass = rider.totalMass + bike.totalMass;
powerWeightRatio = 3; % Rider sustainable power to weight ratio; scientific study avg [W/kg]
Cr = 0.02; % Rolling resistance on typical MTB trail
theta = 7.5; % Incline; max sustained climb [deg]
omegaReg = 100; % Crank RPMs; industry avg [rpm]
omegaClimb = 70; % Crank RPMs for climb; industry avg [rpm]
omegacReg = omegaReg * 2 * pi / 60; % Crank angular velocity [rad/s]
omegacClimb = omegaClimb * 2 * pi / 60; % Crank climb angular velocity [rad/s]
Rw = 0.369; % Wheel radius [m]
vMax = 45 * 1000 / 3600; % 45 kmh industry avg max speed


%% Smallest Cog - Gear 12
N12 = 10; % Smallest possible tooth count; used to provide largest range


%% Chainring
Nc = round(N12 * vMax / (omegacReg * Rw));


%% Largest Cog - Gear 1
% Power Balance
riderPower = powerWeightRatio * rider.totalMass; % [W]
vClimb = riderPower / (mass * g * (Cr * cosd(theta) + sind(theta)));

% Finding Tooth Number
N1 = round(Nc * omegacClimb * Rw / vClimb);
