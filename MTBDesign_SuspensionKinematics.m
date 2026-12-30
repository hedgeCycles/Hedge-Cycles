%% Linkage Sweep (pinned design)
% Chosen Points (rows)
RSTrow = RSTChosen(:)'; % rocker - seat tube pivot
SSRrow = SSRChosen(:)'; % seat stay - rocker pivot at sag
RSrow = RSChosen(:)'; % rocker - shock pivot at sag
SBBrow = SBBChosen(:)'; % shock - frame pivot

% Finding fixed link lengths and sag angles for the chosen design
Lrs = norm(RSrow - RSTrow); % rocker arm to shock
Lcs = norm(CSSSsag - CSBBrow); % chain stay
Lss = norm(SSRrow - CSSSsag); % seat stay, Horst pivot to rocker
psi0 = atan2(RSrow(2) - RSTrow(2), RSrow(1) - RSTrow(1)); % sag rotation
phi0 = atan2(SSRrow(2) - CSSSsag(2), SSRrow(1) - CSSSsag(1)); % sag rotation
axleOffset = Asag - CSSSsag; % axle position on seat stay

% Sweep Setup
nSteps = 111;
LsVec = linspace(Ls, LsComp, nSteps); % shock length, full extension -> full compression [mm]
rot2D = @(t) [cos(t) -sin(t); sin(t) cos(t)];

% Sweep Storage (rows = steps, columns = [x,y]) [mm]
RSSweep = nan(nSteps,2); % rocker - shock pivot
SSRSweep = nan(nSteps,2); % seat stay - rocker pivot
CSSSSweep = nan(nSteps,2); % Horst pivot
ASweep = nan(nSteps,2); % rear axle

% Sweep shock length
RSprev = RSrow;
CSSSprev = CSSSsag;

for l = 1:nSteps
    % Shock eye - rocker circle and shock circle
    [P1,P2] = circleIntersect(RSTrow,Lrs,SBBrow,LsVec(l));

    if any(isnan(P1))
        error("Linkage locks up at shock length %.1f mm (rocker - shock)", LsVec(l));
    end

    if norm(P1 - RSprev) < norm(P2 - RSprev)
        RScurr = P1;
    else
        RScurr = P2;
    end

    RSprev = RScurr;

    % Rocker rotation and SSR
    psiCurr = atan2(RScurr(2) - RSTrow(2), RScurr(1) - RSTrow(1)) - psi0;
    SSRcurr = RSTrow + (rot2D(psiCurr) * (SSRrow - RSTrow)')';

    % Horst pivot - seat stay circle and chain stay circle
    [P1,P2] = circleIntersect(CSBBrow,Lcs,SSRcurr,Lss);

    if any(isnan(P1))
        error("Linkage locks up at shock length %.1f mm (Horst pivot)", LsVec(l));
    end

    if norm(P1 - CSSSprev) < norm(P2 - CSSSprev)
        CSSScurr = P1;
    else
        CSSScurr = P2;
    end

    CSSSprev = CSSScurr;

    % Rear axle
    phiCurr = atan2(SSRcurr(2) - CSSScurr(2), SSRcurr(1) - CSSScurr(1)) - phi0;
    Acurr = CSSScurr + (rot2D(phiCurr) * axleOffset')';

    % Store points
    RSSweep(l,:) = RScurr;
    SSRSweep(l,:) = SSRcurr;
    CSSSSweep(l,:) = CSSScurr;
    ASweep(l,:) = Acurr;
end

% Wheel travel from top-out [mm]
sWheel = ASweep(:,2) - ASweep(1,2);
sWheelSag = interp1(LsVec,sWheel,LsSag); % wheel travel at sag [mm]


%% Contact Patch, CG Height, Wheelbase
% Frame held at sag attitude, ground moves with the rear wheel
RRsag = RPosRot(2) + hBBSag; % rear axle height above ground at sag [mm]
CRSweep = ASweep - [0,RRsag]; % rear contact patch [mm]
hSweep = CG(2) - CRSweep(:,2); % CG height above rear contact patch [mm]
wSweep = FPosRot(1) - ASweep(:,1); % wheelbase [mm]


%% Instant Center
% Seat stay IC - intersection of chain stay line and rocker line (Kennedy)
ICSweep = nan(nSteps,2);

for l = 1:nSteps
    ICSweep(l,:) = lineIntersect(CSBBrow,CSSSSweep(l,:),RSTrow,SSRSweep(l,:));
end


%% Anti-Rise
% Anti-rise line from the rear contact patch through the IC (brake on seat stay)
slopeARSweep = (ICSweep(:,2) - CRSweep(:,2)) ./ (ICSweep(:,1) - CRSweep(:,1));
ARSweep = slopeARSweep ./ (hSweep ./ wSweep);


%% Anti-Squat
% Sprocket Radii
r12 = p / (2 * sin(pi / N12)); % smallest cog radius
rCogs = [r1,r12]; % largest, smallest cog radius
NCogs = [N1,N12]; % largest, smallest cog tooth count

% Anti-Squat and Chain Storage (columns = largest cog, smallest cog)
ASSweep = nan(nSteps,2); % anti-squat
SChain = nan(nSteps,2); % straight length of upper chain run [mm]
psiChain = nan(nSteps,2); % angle of unit vector to chain tangent [rad]

for iCog = 1:2
    rk = rCogs(iCog);

    for l = 1:nSteps
        % Finding Chain Tangent Points
        Acurr = ASweep(l,:);
        betaChain = atan2(Acurr(2),Acurr(1)); % angle from BB to rear axle [rad]
        AMag = norm(Acurr); % distance to rear axle from BB
        gammaChain = acos((rc - rk) / AMag); % angle from rear axle to chain tangent [rad]
        nChain = [cos(betaChain - gammaChain),sin(betaChain - gammaChain)]; % unit vector to chain tangent
        TcCurr = rc * nChain; % chainring tangent point
        TkCurr = Acurr + rk * nChain; % cog tangent point

        % Finding Point P - Upper Chain Line and Rear Axle to IC Line
        PCurr = lineIntersect(TcCurr,TkCurr,Acurr,ICSweep(l,:));

        % Anti-squat line from rear contact patch through P
        slopeAS = (PCurr(2) - CRSweep(l,2)) / (PCurr(1) - CRSweep(l,1));
        ASSweep(l,iCog) = slopeAS / (hSweep(l) / wSweep(l));

        % Store chain geometry for kickback
        SChain(l,iCog) = sqrt(AMag^2 - (rc - rk)^2);
        psiChain(l,iCog) = betaChain - gammaChain;
    end
end


%% Pedal Kickback
% Chain growth from top-out (rear wheel held still) [mm]
GChain = (SChain - SChain(1,:)) + (rc - rCogs) .* (psiChain - psiChain(1,:));

% Crank rotation needed to take up chain growth [deg]
kickback = rad2deg(GChain / rc);

% Kickback targets at bottom-out (largest cog, smallest cog) [deg]
kickbackTarget = [35,15];


%% Results
% Values at top-out, sag, bottom-out
sagVal = @(X) interp1(LsVec,X,LsSag);

fprintf("\n============== MTB DESIGN - SUSPENSION KINEMATICS ==============\n");
fprintf("%-24s %10s %10s %10s\n", "", "Top-out", "Sag", "Bottom");
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Wheel travel [mm]", sWheel(1), sWheelSag, sWheel(end));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Anti-squat " + N1 + "T [%]", 100 * ASSweep(1,1), 100 * sagVal(ASSweep(:,1)), 100 * ASSweep(end,1));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Anti-squat " + N12 + "T [%]", 100 * ASSweep(1,2), 100 * sagVal(ASSweep(:,2)), 100 * ASSweep(end,2));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Anti-rise [%]", 100 * ARSweep(1), 100 * sagVal(ARSweep), 100 * ARSweep(end));
fprintf("%-24s %10.2f %10.2f %10.2f\n", "Kickback " + N1 + "T [deg]", kickback(1,1), sagVal(kickback(:,1)), kickback(end,1));
fprintf("%-24s %10.2f %10.2f %10.2f\n", "Kickback " + N12 + "T [deg]", kickback(1,2), sagVal(kickback(:,2)), kickback(end,2));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "Axle x shift [mm]", 0, sagVal(ASweep(:,1)) - ASweep(1,1), ASweep(end,1) - ASweep(1,1));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "IC x [mm]", ICSweep(1,1), sagVal(ICSweep(:,1)), ICSweep(end,1));
fprintf("%-24s %10.1f %10.1f %10.1f\n", "IC y [mm]", ICSweep(1,2), sagVal(ICSweep(:,2)), ICSweep(end,2));

fprintf("\n--- Targets ---\n");
fprintf("Anti-squat at sag (%dT):  %.1f%% (target %.0f%%)\n", N1, 100 * sagVal(ASSweep(:,1)), 100 * AS);
fprintf("Anti-rise at sag:         %.1f%% (target %.0f%%)\n", 100 * sagVal(ARSweep), 100 * AR);
fprintf("Kickback at bottom (%dT): %.2f deg (target %.0f deg)\n", N1, kickback(end,1), kickbackTarget(1));
fprintf("Kickback at bottom (%dT): %.2f deg (target %.0f deg)\n", N12, kickback(end,2), kickbackTarget(2));
fprintf("================================================================\n");


%% Plots
% Anti-Squat
figure;
hold on;
plot(sWheel,100 * ASSweep(:,1),'LineWidth',1.5,'DisplayName',"Anti-Squat " + Nc + "x" + N1 + "T");
plot(sWheel,100 * ASSweep(:,2),'LineWidth',1.5,'DisplayName',"Anti-Squat " + Nc + "x" + N12 + "T");
yline(100 * AS,'k:','LineWidth',1.5,'DisplayName','Target');
xline(sWheelSag,'k--','LineWidth',1.5,'DisplayName','Sag');
xlabel("Wheel Travel [mm]");
ylabel("Anti-Squat [%]");
title("Anti-Squat Through Travel");
legend('Location','best');
grid on;

% Anti-Rise
figure;
hold on;
plot(sWheel,100 * ARSweep,'LineWidth',1.5,'DisplayName','Anti-Rise');
yline(100 * AR,'k:','LineWidth',1.5,'DisplayName','Target');
xline(sWheelSag,'k--','LineWidth',1.5,'DisplayName','Sag');
xlabel("Wheel Travel [mm]");
ylabel("Anti-Rise [%]");
title("Anti-Rise Through Travel");
legend('Location','best');
grid on;

% Pedal Kickback
figure;
hold on;
plot(sWheel,kickback(:,1),'LineWidth',1.5,'DisplayName',"Kickback " + Nc + "x" + N1 + "T");
plot(sWheel,kickback(:,2),'LineWidth',1.5,'DisplayName',"Kickback " + Nc + "x" + N12 + "T");
yline(kickbackTarget(1),':','Color',[0 0.4470 0.7410],'LineWidth',1.5,'DisplayName',"Target " + N1 + "T");
yline(kickbackTarget(2),':','Color',[0.8500 0.3250 0.0980],'LineWidth',1.5,'DisplayName',"Target " + N12 + "T");
xline(sWheelSag,'k--','LineWidth',1.5,'DisplayName','Sag');
xlabel("Wheel Travel [mm]");
ylabel("Pedal Kickback [deg]");
title("Pedal Kickback Through Travel");
legend('Location','best');
grid on;

% Axle Path
figure;
hold on;
plot(ASweep(:,1),ASweep(:,2),'LineWidth',1.5,'DisplayName','Axle Path');
scatter(sagVal(ASweep(:,1)),sagVal(ASweep(:,2)),60,'filled','DisplayName','Sag');
xlabel("x [mm]");
ylabel("y [mm]");
title("Rear Axle Path (sag frame)");
legend('Location','best');
axis equal;
grid on;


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

function P = lineIntersect(P1,P2,P3,P4)
% Intersection of line P1-P2 with line P3-P4 (NaN if parallel)
cross2 = @(a,b) a(1) * b(2) - a(2) * b(1);
d12 = P2 - P1;
d34 = P4 - P3;
den = cross2(d12,d34);
if abs(den) < 1e-9
    P = [NaN NaN];
    return;
end
t = cross2(P3 - P1,d34) / den;
P = P1 + t * d12;
end