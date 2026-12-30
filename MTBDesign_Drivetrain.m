%% Drivetrain
% Given
g = 9.81; % [m/s^2]
mass = rider.totalMass + bike.totalMass;
powerWeightRatio = 3; % Rider sustainable power to weight ratio; scientific study avg [W/kg]
Cr = 0.02; % Rolling resistance on typical MTB trail
thetaClimb = 7.5; % Incline; max sustained climb [deg]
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
vClimb = riderPower / (mass * g * (Cr * cosd(thetaClimb) + sind(thetaClimb)));

% Finding Tooth Number
N1 = round(Nc * omegacClimb * Rw / vClimb);


%% Gear Ratios
GR1 = Nc / N1;
GR12 = Nc / N12;


%% Results
% Summary Calculations
range = N1 / N12 * 100; % [%]
designGrade = tand(thetaClimb) * 100; % [%]
vMaxActual = omegacReg * Nc / N12 * Rw * 3.6; % [km/h]
capacity = N1 - N12;

% Print Statements
fprintf("\n============== MTB DESIGN - DRIVETRAIN ==============\n");
fprintf("Chainring:          %d T\n", Nc);
fprintf("Cassette:           %d-%d T (N1 calc = %.1f T)\n", N12, N1, N1);
fprintf("Range:              %.0f%%\n", range);
fprintf("Derailleur cap.:    %d teeth\n", capacity);
fprintf("\n--- High Gear (%d x %d) ---\n", Nc, N12);
fprintf("Gear ratio:         %.2f\n", GR12);
fprintf("Speed @ %d rpm:    %.1f km/h\n", omegaReg, vMaxActual);
fprintf("\n--- Low Gear (%d x %d) ---\n", Nc, N1);
fprintf("Gear ratio:         %.2f\n", GR1);
fprintf("Rider power:        %.0f W (%.1f W/kg)\n", riderPower, powerWeightRatio);
fprintf("Design climb:       %.1f deg (%.0f%% grade)\n", thetaClimb, designGrade);
fprintf("Climb speed:        %.1f km/h @ %d rpm\n", vClimb * 3.6, omegaClimb);
fprintf("=====================================================\n");
