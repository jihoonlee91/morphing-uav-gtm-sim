close all
clear
clc

load('T2_polynomial_aerodatabase.mat')
% The breakpoints are stored as integers; trigonometry needs doubles.
dC6_damage.bas.alpha = double(dC6_damage.bas.alpha);
dC6_damage.bas.beta = double(dC6_damage.bas.beta);
dC6_ail.alpha = double(dC6_ail.alpha);
[Alpha,Beta] = meshgrid(dC6_damage.bas.alpha,dC6_damage.bas.beta);

%%
figure
for ii = 1:6
    subplot(2,3,ii)
    contourf(Alpha,Beta,squeeze(dC6_damage.bas.data(:,:,4,ii)).')
    xlabel('Angle of attack, deg')
    ylabel('Angle of sideslip, deg')
    grid on
    colorbar
    switch ii
        case 1
            title('\DeltaC_X')
        case 2
            title('\DeltaC_Y')
        case 3
            title('\DeltaC_Z')
        case 4
            title('\DeltaC_l')
        case 5
            title('\DeltaC_m')
        case 6
            title('\DeltaC_n')
    end
end

%%
figure
for ii = 1:6
    subplot(2,3,ii)
    s = surf(Alpha,Beta,squeeze(dC6_damage.bas.data(:,:,4,ii)).','FaceAlpha',0.8);
    set(s, 'EdgeColor', 'none');
    xlabel('Angle of attack, deg')
    ylabel('Angle of sideslip, deg')
    grid on
    switch ii
        case 1
            title('\DeltaC_X')
        case 2
            title('\DeltaC_Y')
        case 3
            title('\DeltaC_Z')
        case 4
            title('\DeltaC_l')
        case 5
            title('\DeltaC_m')
        case 6
            title('\DeltaC_n')
    end
end

%%
figure
for ii = 1:6
    subplot(2,3,ii)
    plot(dC6_damage.bas.alpha,squeeze(dC6_damage.bas.data(:,7,4,ii)).')
    hold on
    plot(dC6_ail.alpha,squeeze(dC6_ail.data(:,14,7,ii)).'+(-1)^(ii-1)*squeeze(dC6_ail.data(:,14,1,ii)).')
    xlabel('Angle of attack, deg')
    grid on
    switch ii
        case 1
            ylabel('\DeltaC_X (\beta=0)')
        case 2
            ylabel('\DeltaC_Y (\beta=0)')
        case 3
            ylabel('\DeltaC_Z (\beta=0)')
        case 4
            ylabel('\DeltaC_l (\beta=0)')
        case 5
            ylabel('\DeltaC_m (\beta=0)')
        case 6
            ylabel('\DeltaC_n (\beta=0)')
    end
    legend('Morphing','Aileron')
end

%%
figure
for ii = 1:6
    for jj = 1:numel(dC6_damage.bas.alpha)
        XYZ = squeeze(dC6_damage.bas.data(:,7,4,1:3)).';
        alpha = dC6_damage.bas.alpha(jj);
        [CD, CC, CL] = wind_axes_coeffs(XYZ(1,jj), XYZ(2,jj), XYZ(3,jj), alpha, 0);
        DCL(:,jj) = [CD; CC; CL];
    end
    subplot(2,3,ii)
    switch ii
        case {1,2,3}
            plot(dC6_damage.bas.alpha,DCL(ii,:).')
        case {4,5,6}
            plot(dC6_damage.bas.alpha,squeeze(dC6_damage.bas.data(:,7,4,ii)).')
    end
end

for ii = 1:6
    for jj = 1:numel(dC6_ail.alpha)
        XYZ = squeeze(dC6_ail.data(:,14,7,1:3)).'+(-1)^(ii-1)*squeeze(dC6_ail.data(:,14,1,1:3)).';
        alpha = dC6_ail.alpha(jj);
        [CD, CC, CL] = wind_axes_coeffs(XYZ(1,jj), XYZ(2,jj), XYZ(3,jj), alpha, 0);
        DCL(:,jj) = [CD; CC; CL];
    end
    subplot(2,3,ii)
    hold on
    switch ii
        case {1,2,3}
            plot(dC6_ail.alpha,DCL(ii,:).')
        case {4,5,6}
            plot(dC6_ail.alpha,squeeze(dC6_ail.data(:,14,7,ii)).'+(-1)^(ii-1)*squeeze(dC6_ail.data(:,14,1,ii)).')
    end
    xlabel('Angle of attack, deg')
    grid on
    switch ii
        case 1
            ylabel('\DeltaC_D (\beta=0)')
        case 2
            ylabel('\DeltaC_C (\beta=0)')
        case 3
            ylabel('\DeltaC_L (\beta=0)')
        case 4
            ylabel('\DeltaC_l (\beta=0)')
        case 5
            ylabel('\DeltaC_m (\beta=0)')
        case 6
            ylabel('\DeltaC_n (\beta=0)')
    end
    legend('Morphing','Aileron')
end
