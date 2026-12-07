close all
clear
clc

load('T2_polynomial_aerodatabase.mat')
Aero = load('T2_polynomial_aerodatabase.mat');
% set(0,'DefaultLineLineWidth',1);
% The breakpoints are stored as integers; trigonometry and interp1 need doubles.
C6_bas.alpha = double(C6_bas.alpha);
C6_bas.beta = double(C6_bas.beta);
dC6_ail.alpha = double(dC6_ail.alpha);
dC3_ele.alpha = double(dC3_ele.alpha);
dC6_rud.alpha = double(dC6_rud.alpha);
dC6_damage.bas.alpha = double(dC6_damage.bas.alpha);
dC6_damage.bas.beta = double(dC6_damage.bas.beta);

%% Body axes
figure
for ii = 1:6
    subplot(2,3,ii)
    plot(dC6_ail.alpha,squeeze(dC6_ail.data(:,14,7,ii)).'+(-1)^(ii-1)*squeeze(dC6_ail.data(:,14,1,ii)).','--')
    hold on
    xlim([-5 40])
    switch ii
        case {1,3,5}
            plot(dC3_ele.alpha,squeeze(dC3_ele.data(:,14,3,2,(ii+1)/2)).','--')
        case {2,4,6}
            plot(dC3_ele.alpha,dC3_ele.alpha*0,'--')
    end
    plot(dC6_rud.alpha,squeeze(dC6_rud.data(:,14,1,ii)).','--')
    plot(dC6_damage.bas.alpha,squeeze(dC6_damage.bas.data(:,7,4,ii)).','LineWidth',2)
    xlabel('Angle of attack, deg')
    grid on
    grid minor
    switch ii
        case 1
            ylabel('\DeltaC_X (\beta=0)')
            ylim([-1 1]*0.04)
        case 2
            ylabel('\DeltaC_Y (\beta=0)')
            ylim([-1 1]*0.15)
        case 3
            ylabel('\DeltaC_Z (\beta=0)')
            ylim([-1 1]*0.16)
        case 4
            ylabel('\DeltaC_l (\beta=0)')
            ylim([-1 1]*0.04)
        case 5
            ylabel('\DeltaC_m (\beta=0)')
            ylim([-1 1]*0.8)
        case 6
            ylabel('\DeltaC_n (\beta=0)')
            ylim([-1 1]*0.08)
    end
    legend({'Aileron','Elevator','Rudder','Morphing'},'Location','Best')
end

%% Wind Axes
% figure
% for ii = 1:6
%     for jj = 1:numel(dC6_damage.bas.alpha)
%         XYZ = squeeze(dC6_damage.bas.data(:,7,4,1:3)).';
%         alpha = dC6_damage.bas.alpha(jj);
%         body2wind = [cosd(alpha) 0 sind(alpha);
%             -cosd(alpha) 0 -sind(alpha);
%             -sind(alpha) 0 cosd(alpha)];
%         DCL(:,jj) = -body2wind*XYZ(:,jj);
%     end
%     subplot(2,3,ii)
%     switch ii
%         case {1,2,3}
%             plot(dC6_damage.bas.alpha,DCL(ii,:).')
%         case {4,5,6}
%             plot(dC6_damage.bas.alpha,squeeze(dC6_damage.bas.data(:,7,4,ii)).')
%     end
% end
% 
% for ii = 1:6
%     for jj = 1:numel(dC6_ail.alpha)
%         XYZ = squeeze(dC6_ail.data(:,14,7,1:3)).'+(-1)^(ii-1)*squeeze(dC6_ail.data(:,14,1,1:3)).';
%         alpha = dC6_ail.alpha(jj);
%         body2wind = [cosd(alpha) 0 sind(alpha);
%             -cosd(alpha) 0 -sind(alpha);
%             -sind(alpha) 0 cosd(alpha)];
%         DCL(:,jj) = -body2wind*XYZ(:,jj);
%     end
%     subplot(2,3,ii)
%     hold on
%     switch ii
%         case {1,2,3}
%             plot(dC6_ail.alpha,DCL(ii,:).')
%         case {4,5,6}
%             plot(dC6_ail.alpha,squeeze(dC6_ail.data(:,14,7,ii)).'+(-1)^(ii-1)*squeeze(dC6_ail.data(:,14,1,ii)).')
%     end
%     xlabel('Angle of attack, deg')
%     grid on
%     switch ii
%         case 1
%             ylabel('\DeltaC_D (\beta=0)')
%         case 2
%             ylabel('\DeltaC_C (\beta=0)')
%         case 3
%             ylabel('\DeltaC_L (\beta=0)')
%         case 4
%             ylabel('\DeltaC_l (\beta=0)')
%         case 5
%             ylabel('\DeltaC_m (\beta=0)')
%         case 6
%             ylabel('\DeltaC_n (\beta=0)')
%     end
%     legend('Morphing','Aileron')
% end

%%
figure
for ii = 1:3
    subplot(1,3,ii)
    plot(C6_bas.alpha,C6_bas.data(:,14,ii*2-1),'-o')
    xlim([-5 40])
    xlabel('Angle of attack, deg')
    grid on
    grid minor
    switch ii
        case 1
            ylabel('\DeltaC_X (\beta=0)')
%             ylim([-1 1]*0.04)
        case 2
            ylabel('\DeltaC_Z (\beta=0)')
%             ylim([-1 1]*0.16)
        case 3
            ylabel('\DeltaC_m (\beta=0)')
%             ylim([-1 1]*0.8)
    end
end

%%
CX = C6_bas.data(1:23,14,1);
CZ = C6_bas.data(1:23,14,3);
CD = -CX.*cosd(C6_bas.alpha(1:23))-CZ.*sind(C6_bas.alpha(1:23));
CL = CX.*sind(C6_bas.alpha(1:23))-CZ.*cosd(C6_bas.alpha(1:23));
dCX = 2*dC6_damage.bas.data(:,7,4,1);
dCZ = 2*dC6_damage.bas.data(:,7,4,3);
dCD = -dCX.*cosd(dC6_damage.bas.alpha)-dCZ.*sind(dC6_damage.bas.alpha);
dCL = dCX.*sind(dC6_damage.bas.alpha)-dCZ.*cosd(dC6_damage.bas.alpha);
dCD_int = interp1(dC6_damage.bas.alpha,dCD,C6_bas.alpha(1:23));
dCL_int = interp1(dC6_damage.bas.alpha,dCL,C6_bas.alpha(1:23));

figure
plot(C6_bas.alpha(1:23),(CL+2*dCL_int)./(CD+2*dCD_int),'-o')
hold on
plot(C6_bas.alpha(1:23),(CL+1*dCL_int)./(CD+1*dCD_int),'-o')
plot(C6_bas.alpha(1:23),(CL+0*dCL_int)./(CD+0*dCD_int),'-o')
plot(C6_bas.alpha(1:23),(CL-1*dCL_int)./(CD-1*dCD_int),'-o')
plot(C6_bas.alpha(1:23),(CL-2*dCL_int)./(CD-2*dCD_int),'-o')
xlabel('Angle of attack, deg')
ylabel('C_L/C_D')
legend('50% Span','75% Span','100% Span','125% Span','150% Span')
grid on
grid minor

%%
figure
plot((CD+2*dCD_int),(CL+2*dCL_int),'-o')
hold on
plot((CD+1*dCD_int),(CL+1*dCL_int),'-o')
plot((CD+0*dCD_int),(CL+0*dCL_int),'-o')
plot((CD-1*dCD_int),(CL-1*dCL_int),'-o')
plot((CD-2*dCD_int),(CL-2*dCL_int),'-o')
xlim([0 1.2])
ylim([-0.6 1.6])
xlabel('C_D')
ylabel('C_L')
legend('50% Span','75% Span','100% Span','125% Span','150% Span','location','best')
grid on
grid minor

%%
figure
plot(C6_bas.alpha(1:23),(CD+2*dCD_int),'-o')
hold on
plot(C6_bas.alpha(1:23),(CD+1*dCD_int),'-o')
plot(C6_bas.alpha(1:23),(CD+0*dCD_int),'-o')
plot(C6_bas.alpha(1:23),(CD-1*dCD_int),'-o')
plot(C6_bas.alpha(1:23),(CD-2*dCD_int),'-o')
% xlim([0 2])
% ylim([0 2])
xlabel('Angle of attack, deg')
ylabel('C_D')
legend('50% Span','75% Span','100% Span','125% Span','150% Span','location','best')
grid on
grid minor

%%
figure
plot(C6_bas.alpha(1:23),(CL+2*dCL_int),'-o')
hold on
plot(C6_bas.alpha(1:23),(CL+1*dCL_int),'-o')
plot(C6_bas.alpha(1:23),(CL+0*dCL_int),'-o')
plot(C6_bas.alpha(1:23),(CL-1*dCL_int),'-o')
plot(C6_bas.alpha(1:23),(CL-2*dCL_int),'-o')
% xlim([0 2])
% ylim([0 2])
xlabel('Angle of attack, deg')
ylabel('C_L')
legend('50% Span','75% Span','100% Span','125% Span','150% Span','location','best')
grid on
grid minor

%% Cross-wind force coefficient vs sideslip, asymmetric span
% Left tip retracted and right tip extended by the same amount, at the
% alpha of row 10 of the baseline table (12 deg). The morphing increments
% come from the same model as the simulation (morphing_increments.m), so the
% right wing is the mirror image of the left one.
alpha_index = 10;
alpha = C6_bas.alpha(alpha_index);
beta = C6_bas.beta(6:22);          % -20 ... 20 deg, the range of the morphing data
CX = C6_bas.data(alpha_index,6:22,1).';
CY = C6_bas.data(alpha_index,6:22,2).';
CZ = C6_bas.data(alpha_index,6:22,3).';
[~, CC] = wind_axes_coeffs(CX, CY, CZ, alpha, beta);
B = 6.8488;                         % ft, wing span (MWS.b)
dCC = zeros(size(beta));            % increment of a +25/-25 (75 %/125 %) command
for jj = 1:numel(beta)
    [dL, dR] = morphing_increments(Aero, alpha, beta(jj), 100, [0 0 0], 25, -25, B);
    d = dL + dR;
    [~, dCC(jj)] = wind_axes_coeffs(d(1), d(2), d(3), alpha, beta(jj));
end

figure
plot(beta,CC+0*dCC,'-o')
hold on
plot(beta,CC+1*dCC,'-o')
plot(beta,CC+2*dCC,'-o')
xlabel('Angle of sideslip, deg')
ylabel('C_C')
title(sprintf('\\alpha = %g deg', alpha))
legend('100%-100% Span','75%-125% Span','50%-150% Span')
grid on
grid minor
