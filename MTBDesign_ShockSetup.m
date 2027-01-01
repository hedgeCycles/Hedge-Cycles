%% Leverage Ratio Along Sweep
x = Ls - LsVec;
dLR = gradient(sWheel,x);


%% Part Rise per mm of Wheel Travel
% Rear Assembly
dRearAsy = gradient(ASweep(:,2),sWheel); % rear wheel, brakes, cassette

% Seat Stay
SSSweep = (CSSSSweep(:,2) + SSRSweep(:,2)) / 2;
dSS = gradient(SSSweep,sWheel);

% Chain Stay
CSSweep = (CSBBrow(:,2) + CSSSSweep(:,2)) / 2;
dCS = gradient(CSSweep,sWheel);

% Shock / Linkage
SLSweep = (SBBrow(:,2) + RSSweep(:,2)) / 2;
dSL = gradient(SLSweep,sWheel);


%% Shock Force at Sag
% Leverage Ratio at Sag
LRSag = interp1(LsVec,dLR,LsSag);

% Sprung Mass
massRearASY = bike.mass.Cassette + bike.mass.Brakes / 2 + bike.mass.RearWheelTire;
massSS = bike.frame.Seatstay.mass;
massCS = bike.frame.Chainstay.mass;
massSL = bike.mass.ShockLinkage;

% Inertial Sprung Mass
massRearASYInertial = dRearAsy * massRearASY;
massSSInertial = dSS * massSS;
massCSInertial = dCS * massCS;
massSLInertial = dSL * massSL;
totalInertialMass = massRearASYInertial + massSSInertial + massCSInertial + massSLInertial;

% Shock Force at Sag
Nr = poseResults.standing.statics.level.Nr;
WrUnsprung = g * interp1(LsVec,totalInertialMass,LsSag);
WrSprung = Nr - WrUnsprung;
FsSag = LRSag * WrSprung;


%% Equivalent Spring Rate
ks = FsSag / (sag * shockTravel);


%% Wheel Force and Wheel Rate Through Travel
% Shock Force
Fs = ks .* x';

% Wheel Force
Fw = Fs ./ dLR + g * totalInertialMass;

% Wheel Rate
kw = gradient(Fw,sWheel);

% Bottom Out Ratio
bottomOutRatio = Fw(end) / Nr;

% Plotting Wheel Force
figure();
plot(sWheel,Fw,'LineWidth',1.5,'DisplayName','Wheel Force');
hold on;
xline(sWheelSag,'LineWidth',1.5,'LineStyle','--','Color','k','DisplayName','Sag Wheel Travel');
xlabel('Wheel Travel [mm]');
ylabel('Wheel Force [N]');
title('Wheel Force vs. Wheel Travel');
grid on;
legend('Location','northwest');

% Plotting Wheel Rate
figure();
plot(sWheel,kw,'LineWidth',1.5,'DisplayName','Wheel Rate');
hold on;
xline(sWheelSag,'LineWidth',1.5,'LineStyle','--','Color','k','DisplayName','Sag Wheel Travel');
xlabel('Wheel Travel [mm]');
ylabel('Wheel Rate [N/mm]');
title('Wheel Rate vs. Wheel Travel');
grid on;
legend('Location','northwest');


%% Air Spring
% % Variables
% A = NaN; % m^2
% V0 = NaN; % m^3
% Patm = 101325;  % Pa
% 
% % Solving for P0
% FAirSag = FsSag; % at sag force to compress shock is the same
% P0 = (FAirSag + Patm * A) / (A * (V0 / (V0 + A * (x / 1000)))^1.2) - Patm;
% 
% % Solving for Shock Force
% FAir = (P0 + Patm) * A * (V0 / (V0 + A * (x / 1000)))^1.2 - Patm * A;


%% Results - Values as Sag and Bottom-out
sagVal = @(X) interp1(LsVec,X,LsSag);

fprintf("\n============== MTB DESIGN - SHOCK SETUP ==============\n");
fprintf("Rear load (standing):     %7.1f N\n", Nr);
fprintf("Unsprung share (g*m*dy/ds): %5.1f N\n", WrUnsprung);
fprintf("Sprung rear load:         %7.1f N\n", WrSprung);
fprintf("Leverage ratio at sag:    %7.2f\n", LRSag);

fprintf("\n--- Shock ---\n");
fprintf("Shock force at sag:       %7.1f N\n", FsSag);
fprintf("Shock compression at sag: %7.1f mm (%.0f%% of %d mm)\n", sagVal(x), 100 * sag, shockTravel);
fprintf("Coil-equivalent rate:     %7.1f N/mm\n", ks);

fprintf("\n--- Rear wheel ---\n");
fprintf("%-24s %10s %10s %10s\n", "", "Top-out", "Sag", "Bottom");
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Wheel travel [mm]", sWheel(1), sWheelSag, sWheel(end));
fprintf("%-24s %10.2f %10.2f %10.2f\n", "Leverage ratio", dLR(1), LRSag, dLR(end));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Wheel force [N]", Fw(1), sagVal(Fw), Fw(end));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Wheel rate [N/mm]", kw(1), sagVal(kw), kw(end));
fprintf("Bottom-out ratio:         %7.2f x static rear load\n", bottomOutRatio);

% Air spring (once A and V0 are measured)
% fprintf("\n--- Air spring ---\n");
% fprintf("Set pressure (gauge):     %7.1f psi (%.2f bar)\n", p0 / 6894.76, p0 / 1e5);

fprintf("======================================================\n");