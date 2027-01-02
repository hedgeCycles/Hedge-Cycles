%% Rear Wheel + Cog
% y-component force balance
Nr = Fw(end); % [N]
FRAy = Nr; % wheel on seat stay, up [N]

% x-component force balance
FRAx = 0; % vertical landing


%% Seat Stay
% Signed positions at bottom-out (sag frame: x fwd, y up, CCW +) [mm]
LssX = SSRSweep(end,1) - ASweep(end,1); % seat stay horizontal length rel to rear axle, bottom-out [mm]
LssY = SSRSweep(end,2) - ASweep(end,2); % seat stay vertical length rel to rear axle, bottom-out [mm]
rCSx = CSSSSweep(end,1) - ASweep(end,1); % horst pivot horizontal position rel to rear axle, bottom-out [mm]
rCSy = CSSSSweep(end,2) - ASweep(end,2); % horst pivot height rel to rear axle, bottom-out [mm]

% Chainstay
uCS = (CSBBs - CSSSSweep(end,:)) / norm(CSBBs - CSSSSweep(end,:)); % unit vector [-]
thetaCS = atan2d(uCS(2), uCS(1)); % chainstay angle from horizontal, bottom-out [deg]

% Moment balance about rear axle
FCS = (LssX * FRAy - LssY * FRAx) / ((rCSx - LssX) * uCS(2) - (rCSy - LssY) * uCS(1)); % [N]

% x-component force balance
FSSx = -FRAx - FCS * uCS(1); % rocker on seat stay at SSR [N]

% y-component force balance
FSSy = -FRAy - FCS * uCS(2); % rocker on seat stay at SSR [N]


%% Rocker
% Signed positions at bottom-out rel to RST [mm]
dSSR = SSRSweep(end,:) - RSTs; % RST -> SSR [mm]
dRS = RSSweep(end,:) - RSTs; % RST -> RS [mm]

% Shock direction at bottom-out (SBB -> RS)
eSh = (RSSweep(end,:) - SBBs) / norm(RSSweep(end,:) - SBBs); % unit vector [-]

% Moment balance about RST
FsStatic = (dSSR(1) * FSSy - dSSR(2) * FSSx) / (dRS(1) * eSh(2) - dRS(2) * eSh(1)); % [N]

% x-component force balance
Frx = FSSx - FsStatic * eSh(1); % [N]

% y-component force balance
Fry = FSSy - FsStatic * eSh(2); % [N]


%% Results
fprintf('\n===== Rider Loads: Landing at Bottom-Out =====\n');
fprintf('Rear wheel force, Fw(end):  %.1f N\n', Nr);
fprintf('Chainstay angle:            %.1f deg\n', thetaCS);

fprintf('\n--- Rear Wheel ---\n');
fprintf('FRAx:      %8.1f N\n', FRAx);
fprintf('FRAy:      %8.1f N\n', FRAy);

fprintf('\n--- Seat Stay ---\n');
fprintf('FSSx:      %8.1f N\n', FSSx);
fprintf('FSSy:      %8.1f N\n', FSSy);
fprintf('|FSS|:     %8.1f N  (SSR pivot load)\n', hypot(FSSx, FSSy));
csState = {'compression', 'tension'};
fprintf('FCS:       %8.1f N  (chainstay in %s)\n', FCS, csState{(FCS > 0) + 1});

fprintf('\n--- Rocker ---\n');
fprintf('FsStatic:  %8.1f N  (shock force)\n', FsStatic);
fprintf('Check LR*Fw: %6.1f N  (virtual work)\n', dLR(end) * Nr);
fprintf('Frx:       %8.1f N\n', Frx);
fprintf('Fry:       %8.1f N\n', Fry);
fprintf('|Fr|:      %8.1f N  (RST pivot load)\n', hypot(Frx, Fry));
fprintf('Note: signs are in the sag frame (x fwd, y up).\n');


%% Store Results
% Rear Wheel
riderLoads.bottomOut.Nr = Nr; % [N]
riderLoads.bottomOut.FRAx = FRAx; % [N]
riderLoads.bottomOut.FRAy = FRAy; % [N]

% Seat Stay
riderLoads.bottomOut.FSSx = FSSx; % [N]
riderLoads.bottomOut.FSSy = FSSy; % [N]
riderLoads.bottomOut.FSS = hypot(FSSx, FSSy); % SSR pivot load [N]
riderLoads.bottomOut.FCS = FCS; % [N]

% Rocker
riderLoads.bottomOut.FsStatic = FsStatic; % [N]
riderLoads.bottomOut.Frx = Frx; % [N]
riderLoads.bottomOut.Fry = Fry; % [N]
riderLoads.bottomOut.Fr = hypot(Frx, Fry); % RST pivot load [N]


%% Clear Local Variables
clear Nr FRAy FRAx LssX LssY rCSx rCSy uCS thetaCS FCS ...
    FSSx FSSy dSSR dRS eSh FsStatic Frx Fry csState;