%% Braking
% Finding acceleration for standard CPSC 1512 braking
vf = 0; % final velocity [m/s]
vi = 6.71; % initial velocity [m/s]
d = 4.57; % stopping distance [m]
aBrake = vi^2 / (2 * d);

% Finding braking force
NrBrake = poseResults.standing.statics.desc.Nr(1); % [N]
FbRear = mu * NrBrake; % [N]


%% Rear Wheel + Brake Rotor
% Brake Rotor
rRotorRearEff = 90; % placeholder [mm]

% Moment balance about rear axle
FcalRear = FbRear * RR / rRotorRearEff; % rear caliper force [N]

% x-component force balance
FRAx = FcalRear + FbRear; % [N]

% y-component force balance
FRAy = poseResults.standing.statics.desc.Nr(1); % [N]


%% Seat Stay
% Moment arms
hcalRear = 30; % FcalRear height about RA; placeholder [mm]
LssX = SSRs(1) - RPosRot(1); % seat stay horizontal length rel to rear axle [mm]
LssY = SSRs(2) - RPosRot(2); % seat stay vertical length rel to rear axle [mm]
hCS = CSSSs(2) - RPosRot(2); % horst pivot height above rear axle [mm]

% y-component force balance
FSSy = -FRAy; % [N]

% Moment balance about rear axle
FSSx = (1 / LssY) * (FcalRear * hcalRear - FSSy * LssX); % [N]

% x-component force balance
FCS = FSSx + FRAx - FcalRear;


%% Rocker
% x-component force balance
Frx = FSSx; % [N]

% Moment arms (magnitudes, same as hand derivation)
LrSSRx = abs(SSRs(1) - RSTs(1)); % rocker pivot to SSR, horizontal [mm]
LrSSRy = abs(SSRs(2) - RSTs(2)); % rocker pivot to SSR, vertical [mm]
LrRSx  = abs(RSs(1) - RSTs(1));  % rocker pivot to shock eye, horizontal [mm]

% Moment balance about RST
FsStatic = (FSSx * LrSSRy - FSSy * LrSSRx) / LrRSx; % [N]

% y-component force balance
Fry = FSSy - FsStatic; % [N]


%% Results
fprintf('\n===== Rider Loads: Braking (CPSC 1512) =====\n');
fprintf('Braking decel (reference):   %.2f m/s^2 (%.2f g)\n', aBrake, aBrake/g);
fprintf('Rear normal force, braking:  %.1f N\n', NrBrake);
fprintf('Rear braking force (mu*Nr):  %.1f N\n', FbRear);
fprintf('Rotor eff. radius:           %.0f mm (placeholder)\n', rRotorRearEff);
fprintf('Caliper height above RA:     %.0f mm (placeholder)\n', hcalRear);

fprintf('\n--- Rear Wheel + Brake Rotor ---\n');
fprintf('FcalRear:  %8.1f N\n', FcalRear);
fprintf('FRAx:      %8.1f N\n', FRAx);
fprintf('FRAy:      %8.1f N\n', FRAy);

fprintf('\n--- Seat Stay ---\n');
fprintf('LssX, LssY:  %.1f, %.1f mm\n', LssX, LssY);
fprintf('FSSx:      %8.1f N\n', FSSx);
fprintf('FSSy:      %8.1f N\n', FSSy);
fprintf('|FSS|:     %8.1f N  (SSR pivot load)\n', hypot(FSSx, FSSy));
csState = {'compression', 'tension'};
fprintf('FCS:       %8.1f N  (chainstay in %s)\n', FCS, csState{(FCS > 0) + 1});

fprintf('\n--- Rocker ---\n');
fprintf('LrSSRx, LrSSRy, LrRSx:  %.1f, %.1f, %.1f mm\n', LrSSRx, LrSSRy, LrRSx);
fprintf('FsStatic:  %8.1f N  (shock force)\n', FsStatic);
fprintf('Frx:       %8.1f N\n', Frx);
fprintf('Fry:       %8.1f N\n', Fry);
fprintf('|Fr|:      %8.1f N  (RST pivot load)\n', hypot(Frx, Fry));
fprintf('Note: negative values act opposite to the FBD arrow.\n');


%% Store Results
% Rear Wheel + Brake Rotor
riderLoads.braking.FbRear = FbRear; % [N]
riderLoads.braking.FcalRear = FcalRear; % [N]
riderLoads.braking.FRAx = FRAx; % [N]
riderLoads.braking.FRAy = FRAy; % [N]

% Seat Stay
riderLoads.braking.FSSx = FSSx; % [N]
riderLoads.braking.FSSy = FSSy; % [N]
riderLoads.braking.FSS = hypot(FSSx, FSSy); % SSR pivot load [N]
riderLoads.braking.FCS = FCS; % [N]

% Rocker
riderLoads.braking.FsStatic = FsStatic; % [N]
riderLoads.braking.Frx = Frx; % [N]
riderLoads.braking.Fry = Fry; % [N]
riderLoads.braking.Fr = hypot(Frx, Fry); % RST pivot load [N]


%% Clear Local Variables
clear vf vi d aBrake NrBrake FbRear rRotorRearEff FcalRear FRAx FRAy ...
    hcalRear LssX LssY hCS FSSy FSSx FCS Frx LrSSRx LrSSRy LrRSx ...
    FsStatic Fry csState;