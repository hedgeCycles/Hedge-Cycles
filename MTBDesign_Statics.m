%% MTB DESIGN - BICYCLE STATICS -------------------------------------------
% Nomenclature:
% 
% 
% Purpose: 
% Using the geometrically constrained frame points to determine the
% constrains imposed by the statics of the system.
% -------------------------------------------------------------------------


%% Housekeeping
% Structure
results = struct();


%% Inputs
% Bring in Geometry results
%run('MTBDesign_FrameGeometry.m'); 

% Gravity
g = 9.81; % [m/s^2]

% Masses
mRider = rider.totalMass; % rider mass [kg]
mBike = bike.totalMass; % projected bike mass [kg]
m = mRider + mBike;

% CoM Location for Seated Riding
xG = CG(1); % from BB
yG = CG(2); % from BB
xp = xG - RPos(1); % distance from rear contact
h = yG + hBB; % height above ground

% Accelerations
aBrakeDesc = 0.5 * g; % braking while descending [m/s^2]
aAccelClimb = 0 * g; % steady climb [m/s^2]

% Friction
mu = 0.7; % tire ground friction [-]

% Angles
thD = 0:5:35; % descent angle [deg]
thC =  0:5:30; % ascent angle [deg]


%% Statics
% Level Ground
results.level.Nr = m * g * (1 - xp / w); % rear normal force [N]
results.level.Nf = m * g * xp / w; % front normal force [N]
results.level.frontFrac = xp / w; % fraction of weight on front [-]

% Descending & Braking (ground tilted down by thD)
results.desc.th = thD;
results.desc.Nf = 1 / w * (m * g * (sind(thD) * h + cosd(thD) * xp) + m * aBrakeDesc * h); % front normal force [N]
results.desc.Nr = m * g * cosd(thD) - results.desc.Nf; % rear normal force [N]
results.desc.brakingFReq = m * aBrakeDesc + m * g * sind(thD); % braking force needed [N]
results.desc.muReq = results.desc.brakingFReq ./ (m * g * cosd(thD)); % [-]
results.desc.aMaxg = ((w - xp) * cosd(thD) - h * sind(thD)) / h; % pitch-over decel / g [gs]
results.desc.thMax = atand((w - xp) / h); % steepest possible descent, no braking [deg]
results.desc.noPitch = results.desc.Nr > 0; % rear wheel stays down 
results.desc.gripOK = results.desc.muReq <= mu; % tires can supply braking force

% Accelerating & Ascending (ground tilted up by thC)
results.climb.th = thC;
results.climb.Nf = 1 / w * (-m * aAccelClimb * h + m * g * (cosd(thC) * xp - sind(thC) * h)); % front normal force [N]
results.climb.Nr = m * g * cosd(thC) - results.climb.Nf; % rear normal force [N]
results.climb.fr = m * aAccelClimb + m * g * sind(thC); % rear friction force; front wheel not driven [N]
results.climb.muReq = results.climb.fr ./ results.climb.Nr; % rear friction needed [-]
results.climb.aMaxg = (xp * cosd(thC) - h * sind(thC)) / h; % front lift accel / g [gs]
results.climb.thMax = atand(xp / h); % steepest climb, steady speed [deg]
results.climb.frontDown = results.climb.Nf > 0; % front wheel stays down
results.climb.tractionOK = results.climb.muReq <= mu; % rear tire doesn't spin 


%% Display Results
ok = {'FAIL', 'ok'};   % flag labels, indexed by logical+1

fprintf('\n================ STATICS SUMMARY ================\n');
fprintf('Rider pose: %s\n', riderPose);
fprintf('Inputs: m = %.1f kg, w = %.1f mm, xp = %.1f mm, h = %.1f mm, mu = %.2f\n', ...
        m, w, xp, h, mu);
fprintf('        braking = %.2f g, climbing accel = %.2f g\n', aBrakeDesc/g, aAccelClimb/g);

% Level ground
fprintf('\n--- Level ground ---\n');
fprintf('Front load: %7.1f N  (%.1f%%)\n', results.level.Nf, 100*results.level.frontFrac);
fprintf('Rear load:  %7.1f N  (%.1f%%)\n', results.level.Nr, 100*(1 - results.level.frontFrac));

% Limits
fprintf('\n--- Limits (steady speed) ---\n');
fprintf('Steepest descent before pitch-over: %5.1f deg\n', results.desc.thMax);
fprintf('Steepest climb before front lift:   %5.1f deg\n', results.climb.thMax);

% Descending table
fprintf('\n--- Descending & braking at %.2f g ---\n', aBrakeDesc/g);
fprintf('%7s %9s %9s %10s %7s %9s %9s %7s\n', ...
        'th[deg]','Nf[N]','Nr[N]','Fbrake[N]','muReq','aMax[g]','Pitch','Grip');
for k = 1:numel(results.desc.th)
    fprintf('%7.1f %9.1f %9.1f %10.1f %7.2f %9.2f %9s %7s\n', ...
        results.desc.th(k), results.desc.Nf(k), results.desc.Nr(k), ...
        results.desc.brakingFReq(k), results.desc.muReq(k), results.desc.aMaxg(k), ...
        ok{results.desc.noPitch(k)+1}, ok{results.desc.gripOK(k)+1});
end

% Climbing table
fprintf('\n--- Climbing, accel %.2f g ---\n', aAccelClimb/g);
fprintf('%7s %9s %9s %9s %7s %9s %9s %9s\n', ...
        'th[deg]','Nf[N]','Nr[N]','Fdrive[N]','muReq','aMax[g]','FrontDn','Traction');
for k = 1:numel(results.climb.th)
    fprintf('%7.1f %9.1f %9.1f %9.1f %7.2f %9.2f %9s %9s\n', ...
        results.climb.th(k), results.climb.Nf(k), results.climb.Nr(k), ...
        results.climb.fr(k), results.climb.muReq(k), results.climb.aMaxg(k), ...
        ok{results.climb.frontDown(k)+1}, ok{results.climb.tractionOK(k)+1});
end
fprintf('=================================================\n');