%% BB + Crank
% Pedal force
Fp = 1200; % ISO standard [N]

% Moment balance
Fchain = Fp * Lcrank / rc; % chain tension force [N]

% x-component force balance
FBBx = -Fchain; % [N]

% y-component force balance
FBBy = Fp; % [N]


%% Rear Wheel + COG
% Moment balance
Ft10T = Fchain * r12 / RR; % 10T cog tractive force [N]
Ft52T = Fchain * r1 / RR; % 52T cog tractive force [N]

% x-component force balance
FRAx10T = -(Ft10T + Fchain); % [N]
FRAx52T = -(Ft52T + Fchain); % [N]

% y-component force balance
FRAy = poseResults.standing.statics.climb.Nr(1); % [N]


%% Seat Stay
% Moment arms
LssX = SSRs(1) - RPosRot(1); % seat stay horizontal length rel to rear axle [mm]
LssY = SSRs(2) - RPosRot(2); % seat stay vertical length rel to rear axle [mm]

% y-component force balance
FSSy = -FRAy; % [N]

% Moment balance
FSSx = -FSSy * LssX / LssY; % [N]

% x-component force balance
FCS10T = FSSx + FRAx10T; % [N]
FCS52T = FSSx + FRAx52T; % [N]


%% Rocker
% x-component force balance
Frx = FSSx; % [N]

% Moment balance
FsStatic = (FSSx * LrSSRy - FSSy * LrSSRx) / LrRSx; % [N]

% y-component force balance
Fry = FSSy - FsStatic; % [N]


%% Results
fprintf('\n===== Rider Loads: Pedalling (ISO 4210-6) =====\n');
fprintf('Pedal force:               %.0f N\n', Fp);
fprintf('Crank length:              %.1f mm\n', Lcrank);
fprintf('Chainring radius (rc):     %.1f mm\n', rc);
fprintf('Cog radius 52T / 10T:      %.1f / %.1f mm\n', r1, r12);

fprintf('\n--- BB + Crank ---\n');
fprintf('Fchain:    %8.1f N\n', Fchain);
fprintf('FBBx:      %8.1f N\n', FBBx);
fprintf('FBBy:      %8.1f N\n', FBBy);

fprintf('\n--- Rear Wheel + Cog ---\n');
fprintf('                 52T        10T\n');
fprintf('Ft:        %8.1f   %8.1f N\n', Ft52T, Ft10T);
fprintf('FRAx:      %8.1f   %8.1f N\n', FRAx52T, FRAx10T);
fprintf('FRAy:      %8.1f N\n', FRAy);
fprintf('Traction limit (mu*Nr):  %.1f N\n', mu * FRAy);

fprintf('\n--- Seat Stay ---\n');
fprintf('FSSx:      %8.1f N\n', FSSx);
fprintf('FSSy:      %8.1f N\n', FSSy);
fprintf('|FSS|:     %8.1f N  (SSR pivot load)\n', hypot(FSSx, FSSy));
csState = {'compression', 'tension'};
fprintf('FCS 52T:   %8.1f N  (chainstay in %s)\n', FCS52T, csState{(FCS52T > 0) + 1});
fprintf('FCS 10T:   %8.1f N  (chainstay in %s)\n', FCS10T, csState{(FCS10T > 0) + 1});

fprintf('\n--- Rocker ---\n');
fprintf('FsStatic:  %8.1f N  (shock force)\n', FsStatic);
fprintf('Frx:       %8.1f N\n', Frx);
fprintf('Fry:       %8.1f N\n', Fry);
fprintf('|Fr|:      %8.1f N  (RST pivot load)\n', hypot(Frx, Fry));
fprintf('Note: negative values act opposite to the FBD arrow.\n');


%% Store Results
% BB + Crank
riderLoads.pedalling.Fp = Fp; % [N]
riderLoads.pedalling.Fchain = Fchain; % [N]
riderLoads.pedalling.FBBx = FBBx; % [N]
riderLoads.pedalling.FBBy = FBBy; % [N]

% Rear Wheel + Cog
riderLoads.pedalling.Ft52T = Ft52T; % [N]
riderLoads.pedalling.Ft10T = Ft10T; % [N]
riderLoads.pedalling.FRAx52T = FRAx52T; % [N]
riderLoads.pedalling.FRAx10T = FRAx10T; % [N]
riderLoads.pedalling.FRAy = FRAy; % [N]

% Seat Stay
riderLoads.pedalling.FSSx = FSSx; % [N]
riderLoads.pedalling.FSSy = FSSy; % [N]
riderLoads.pedalling.FSS = hypot(FSSx, FSSy); % SSR pivot load [N]
riderLoads.pedalling.FCS52T = FCS52T; % [N]
riderLoads.pedalling.FCS10T = FCS10T; % [N]

% Rocker
riderLoads.pedalling.FsStatic = FsStatic; % [N]
riderLoads.pedalling.Frx = Frx; % [N]
riderLoads.pedalling.Fry = Fry; % [N]
riderLoads.pedalling.Fr = hypot(Frx, Fry); % RST pivot load [N]


%% Clear Local Variables
clear Fp Fchain FBBx FBBy Ft10T Ft52T FRAx10T FRAx52T FRAy ...
    FSSy FSSx FCS10T FCS52T Frx FsStatic Fry csState LssY LssX;