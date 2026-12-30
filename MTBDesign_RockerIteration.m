%% Rocker Points
% Find Seat Stay Angular Rotation
deltaSWheel = dR;
deltaPhiSS = atand(deltaSWheel / (xIC - RPosRot(1)));

% Define iterative variables
RSTCoefVec = linspace(0.4,0.6,13); % how far up rocker sits on the seat tube
Lr1Vec = linspace(40,100,61); % length of rocker arm from rst to ssr
eVec = linspace(5,50,11); % shock eye height above rst\

% Sweep Setup
nSteps = 111;
LsVec = linspace(Ls, LsComp, nSteps); % shock length, full extension -> full compression [mm]
rot2D = @(t) [cos(t) -sin(t); sin(t) cos(t)];

% Fixed Points (rows)
CSBBrow = CSBB(:)'; % main pivot
CSSSsag = SSRA(:)'; % Horst pivot at sag
Asag = RPosRot(:)'; % rear axle at sag

% Result Storage (i = rocker pivot, j = Lr1, k = e)
nI = length(RSTCoefVec); nJ = length(Lr1Vec); nM = length(eVec);
progression = nan(nI,nJ,nM);
rockerRotation = nan(nI,nJ,nM);
wheelTravel = nan(nI,nJ,nM);
gammaMin = nan(nI,nJ,nM);
gammaMax = nan(nI,nJ,nM);
LRCurveStore = cell(nI,nJ,nM);
sWheelStore = cell(nI,nJ,nM);

% Point Storage (last dimension = [x,y])
RSTStore = nan(nI,nJ,nM,2); % rocker - seat tube pivot
SSRStore = nan(nI,nJ,nM,2); % seat stay - rocker pivot
RSStore = nan(nI,nJ,nM,2); % rocker - shock pivot
SBBStore = nan(nI,nJ,nM,2); % shock - frame pivot

% Leverage Ratio Storage
LRSag = nan(nI,nJ,nM); % leverage ratio at sag
LRStart = nan(nI,nJ,nM); % leverage ratio at top-out
LREnd = nan(nI,nJ,nM); % leverage ratio at bottom-out
sagFraction = nan(nI,nJ,nM); % wheel travel at LsSag / total travel

% Building rocker designs
for i = 1:length(RSTCoefVec)
    % Finding RST
    RSTCoef = RSTCoefVec(i);
    RST = RSTCoef * [seatTubeSagx,seatTubeSagy];

    RSTToICMag = norm(RST - IC);

    for j = 1:length(Lr1Vec)
        % Finding SSR
        Lr1 = Lr1Vec(j);
        SSR = Lr1 * (RST - IC) / RSTToICMag + RST;

        % Finding rocker angular rotation
        deltaPsiR = deltaPhiSS * ((Lr1 + RSTToICMag) / Lr1);

        % Finding perpendicular distance to shock centerline
        dPerp = (xIC - RPosRot(1)) / ((Lr1 + RSTToICMag) * LR / Lr1);

        for k = 1:length(eVec)
            % Finding RS and SBB
            e = eVec(k);
            RS = RST + [dPerp,e];
            SBB = RS - [0,LsSag];

            % Finding fixed link lengths and sag angles
            Lrs = norm(RS - RST); % rocker arm to shock
            Lcs = norm(CSSSsag - CSBBrow); % chain stay
            Lss = norm(SSR - CSSSsag); % seat stay, Horst pivot to rocker
            psi0 = atan2(RS(2) - RST(2), RS(1) - RST(1)); % sag rotation
            phi0 = atan2(SSR(2) - CSSSsag(2), SSR(1) - CSSSsag(1)); % sag rotation
            axleOffset = Asag - CSSSsag; % axle position on seat stay

            % Sweep shock length
            RSprev = RS;
            CSSSprev = CSSSsag;
            Ay = nan(1,nSteps);
            psi = nan(1,nSteps);
            gammaSweep = nan(1,nSteps);
            valid = true;

            for l = 1:nSteps
                % Shock eye - rocker circle and shock circle
                [P1,P2] = circleIntersect(RST,Lrs,SBB,LsVec(l));

                if any(isnan(P1))
                    valid = false;
                    break;
                end
                
                if norm(P1 - RSprev) < norm(P2 - RSprev)
                    RScurr = P1;
                else
                    RScurr = P2; 
                end

                RSprev = RScurr;

                % Rocker rotation and SSR
                psi(l) = atan2(RScurr(2) - RST(2), RScurr(1) - RST(1)) - psi0;
                SSRcurr = RST + (rot2D(psi(l)) * (SSR - RST)')';

                % Horst pivot - seat stay circle and chain stay circle
                [P1,P2] = circleIntersect(CSBBrow,Lcs,SSRcurr,Lss);

                if any(isnan(P1))
                    valid = false; 
                    break; 
                end

                if norm(P1 - CSSSprev) < norm(P2 - CSSSprev)
                    CSSScurr = P1; 
                else
                    CSSScurr = P2; 
                end

                CSSSprev = CSSScurr;

                % Rear axle
                phi = atan2(SSRcurr(2) - CSSScurr(2),SSRcurr(1) - CSSScurr(1)) - phi0;
                Acurr = CSSScurr + (rot2D(phi) * axleOffset')';
                Ay(l) = Acurr(2);

                % Shock arm angle
                v1 = RScurr - RST;
                v2 = RScurr - SBB;
                gammaSweep(l) = acosd(dot(v1,v2) / (norm(v1) * norm(v2)));
            end

            % Results
            if valid
                sWheel = Ay - Ay(1); % wheel travel from top-out [mm]
                LRCurve = diff(sWheel) ./ (-diff(LsVec)); % leverage ratio between steps
                progression(i,j,k) = 1 - LRCurve(end) / LRCurve(1);
                rockerRotation(i,j,k) = abs(rad2deg(psi(end) - psi(1)));
                wheelTravel(i,j,k) = sWheel(end);
                gammaMin(i,j,k) = min(gammaSweep);
                gammaMax(i,j,k) = max(gammaSweep);
                LRCurveStore{i,j,k} = LRCurve;
                sWheelStore{i,j,k} = sWheel(2:end);

                RSTStore(i,j,k,:) = RST;
                SSRStore(i,j,k,:) = SSR;
                RSStore(i,j,k,:) = RS;
                SBBStore(i,j,k,:) = SBB;

                LsMid = (LsVec(1:end-1) + LsVec(2:end)) / 2; % shock length at each LR point
                LRSag(i,j,k) = interp1(LsMid,LRCurve,LsSag);
                LRStart(i,j,k) = LRCurve(1);
                LREnd(i,j,k) = LRCurve(end);
                sagFraction(i,j,k) = interp1(LsVec,sWheel,LsSag) / sWheel(end);
            end
        end
    end
end


%% Plotting Rocker Iteration Results
iPlot = 1; % which rocker pivot position (index into RSTCoefVec) to plot

% Progression vs Lr1
figure();
hold on;
grid on;
for k = 1:nM
    plot(Lr1Vec,squeeze(progression(iPlot,:,k)) * 100,'-o','LineWidth',1.5,'DisplayName',"e = " + eVec(k) + " mm");
end
yline(20,'k--','LineWidth',1.5,'DisplayName','Progression Target');
title("Rocker Pivot at " + RSTCoefVec(iPlot) + " of Seat Tube");
xlabel("Lr1 [mm]");
ylabel("LR Progression [%]");
ylim([-1300 1300]);
legend('Location','northeastoutside');
hold off;

% Rocker Rotation vs Lr1
figure();
hold on;
grid on;
for k = 1:nM
    plot(Lr1Vec,squeeze(rockerRotation(iPlot,:,k)),'-o','LineWidth',1.5,'DisplayName',"e = " + eVec(k) + " mm");
end
yline(55,'k--','LineWidth',1.5,'DisplayName','Rotation Range');
yline(65,'k--','LineWidth',1.5,'HandleVisibility','off');
xlabel("Lr1 [mm]");
ylabel("Rocker Rotation [deg]");
legend('Location','northeastoutside');
hold off;


%% Candidate Designs
good = progression >= 0.15 & progression <= 0.25 & ...
    rockerRotation >= 55 & rockerRotation <= 65 & ...
    gammaMin >= 30 & gammaMax <= 150;
idx = find(good);
[iG,jG,kG] = ind2sub(size(progression),idx);

candidates = table(RSTCoefVec(iG)',Lr1Vec(jG)',eVec(kG)', ...
    progression(idx)*100,rockerRotation(idx),LRSag(idx),LRStart(idx),LREnd(idx), ...
    wheelTravel(idx),sagFraction(idx), ...
    'VariableNames',{'RSTCoef','Lr1','e','Prog_pct','Rot_deg','LR_sag','LR_start','LR_end','Travel','SagFrac'});
disp(candidates);


%% Chosen Design Results
% Pinned Design
RSTCoefPin = 0.5833; % rocker pivot position along seat tube
Lr1Pin = 64; % rocker arm length, rst to ssr [mm]
ePin = 36.5; % shock eye height above rst [mm]

[~,iPick] = min(abs(RSTCoefVec - RSTCoefPin));
[~,jPick] = min(abs(Lr1Vec - Lr1Pin));
[~,kPick] = min(abs(eVec - ePin));

% Warn if the pinned design no longer meets the candidate limits
if ~any(iG == iPick & jG == jPick & kG == kPick)
    warning("Pinned rocker (RSTCoef = %.4f, Lr1 = %.1f mm, e = %.1f mm) is outside the candidate limits", ...
        RSTCoefVec(iPick), Lr1Vec(jPick), eVec(kPick));
end

RSTChosen = squeeze(RSTStore(iPick,jPick,kPick,:));
SSRChosen = squeeze(SSRStore(iPick,jPick,kPick,:));
RSChosen = squeeze(RSStore(iPick,jPick,kPick,:));
SBBChosen = squeeze(SBBStore(iPick,jPick,kPick,:));

% Leverage Ratio Graph of Chosen Design
figure;
hold on;
grid on;
plot(sWheelStore{iPick,jPick,kPick},LRCurveStore{iPick,jPick,kPick},'LineWidth',1.5,'DisplayName','Leverage Ratio');
xline(sag * wheelTravel(iPick,jPick,kPick),'k--','LineWidth',1.5,'DisplayName','Sag');
title("Lr1 = " + Lr1Vec(jPick) + " mm, e = " + eVec(kPick) + " mm");

fprintf("\n============== MTB DESIGN - REAR SUSPENSION ==============\n");
fprintf("Rocker pivot at %.2f of seat tube, Lr1 = %.1f mm, e = %.1f mm\n", RSTCoefVec(iPick), Lr1Vec(jPick), eVec(kPick));
fprintf("\n--- Points at Sag [mm] ---\n");
fprintf("IC:                      (%.1f, %.1f)\n", IC);
fprintf("Main pivot (CSBB):       (%.1f, %.1f)\n", CSBB);
fprintf("Horst pivot (CSSS):      (%.1f, %.1f)\n", CSSSsag);
fprintf("Rear axle:               (%.1f, %.1f)\n", Asag);
fprintf("Rocker pivot (RST):      (%.1f, %.1f)\n", RSTChosen);
fprintf("Seat stay-rocker (SSR):  (%.1f, %.1f)\n", SSRChosen);
fprintf("Rocker-shock (RS):       (%.1f, %.1f)\n", RSChosen);
fprintf("Shock-frame (SBB):       (%.1f, %.1f)\n", SBBChosen);
fprintf("\n--- Leverage Ratio ---\n");
fprintf("At top-out:  %.2f\n", LRStart(iPick,jPick,kPick));
fprintf("At sag:      %.2f\n", LRSag(iPick,jPick,kPick));
fprintf("At bottom:   %.2f\n", LREnd(iPick,jPick,kPick));
fprintf("Progression: %.1f%%\n", progression(iPick,jPick,kPick)*100);
fprintf("\n--- Travel ---\n");
fprintf("Wheel travel:     %.1f mm\n", wheelTravel(iPick,jPick,kPick));
fprintf("Rocker rotation:  %.1f deg\n", rockerRotation(iPick,jPick,kPick));
fprintf("Sag fraction:     %.2f\n", sagFraction(iPick,jPick,kPick));
fprintf("Shock arm angle:  %.0f to %.0f deg\n", gammaMin(iPick,jPick,kPick), gammaMax(iPick,jPick,kPick));
fprintf("===========================================================\n");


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
