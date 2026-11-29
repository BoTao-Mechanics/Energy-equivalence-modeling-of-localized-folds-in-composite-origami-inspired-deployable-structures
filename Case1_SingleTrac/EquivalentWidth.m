%% Equivalent hinge width of a TRAC boom
% Nonlinear sectional bending stiffness and compliance equivalence
% Unit system: N, m, rad
clear; clc;

%% 1. Parameters
Lf = 2.0e-3;         % flattened-region length [m]
Lp = 100e-3;         % length of ONE transition region [m]
Bf = 0.0394;         % flattened sectional bending stiffness [N*m^2]
Bn = 2.72;          % natural sectional bending stiffness [N*m^2]
theta_n = deg2rad(90); % natural cross-sectional angle [rad]
c0 = 2.886;            % initial slope of transition function

%% 2. Transition function and nonlinear bending stiffness
% g(0)=0, g(1)=1, g'(0)=c0, g'(1)=0
g = @(xi) 2.*xi - xi.^2 + (c0 - 2).*xi.*(1 - xi).^2;

% F(theta) = 3*theta/2 - 2*sin(theta) + sin(2*theta)/4
% Phi(q) = F(q*theta_n) / (q^3*F(theta_n)), Phi(0)=0
Phi = @(q) normalizedSectionStiffness(q, theta_n);
B = @(xi) Bf + (Bn - Bf).*Phi(g(xi));

%% 3. Numerical integration of bending compliance
% I is the nondimensional compliance integral
I = integral(@(xi) Bf./B(xi), 0, 1, ...
    'RelTol', 1e-10, 'AbsTol', 1e-12);

Cf = Lf/Bf;          % compliance of flattened region [1/(N*m)]
Ct = (Lp/Bf)*I;      % compliance of ONE transition region [1/(N*m)]
Cfold = Cf + 2*Ct;   % total localized-fold compliance [1/(N*m)]

%% 4. Equivalent rotational stiffness and hinge width
Kfold = 1/Cfold;       % rotational stiffness [N*m/rad]
weq = Bf*Cfold;        % equivalent hinge width [m]
weq_check = Lf+2*Lp*I;

%% 5. Display results
fprintf('=============================================\n');
fprintf('TRAC boom equivalent hinge width calculation\n');
fprintf('=============================================\n');
fprintf('Lf                 = %.4f mm\n', Lf*1e3);
fprintf('Lp (one side)      = %.4f mm\n', Lp*1e3);
fprintf('Bf                 = %.6f N*m^2\n', Bf);
fprintf('Bn                 = %.6f N*m^2\n', Bn);
fprintf('theta_n            = %.4f deg\n', rad2deg(theta_n));
fprintf('c0                 = %.4f\n', c0);
fprintf('Integral I         = %.12f\n', I);
fprintf('Cf                 = %.12f 1/(N*m)\n', Cf);
fprintf('Ct (one side)      = %.12f 1/(N*m)\n', Ct);
fprintf('Cfold              = %.12f 1/(N*m)\n', Cfold);
fprintf('Kfold              = %.9f N*m/rad\n', Kfold);
fprintf('weq                = %.9f mm\n', weq*1e3);
fprintf('weq (check)        = %.9f mm\n', weq_check*1e3);
assert(abs(weq-weq_check) < 1e-12, 'Energy-equivalence check failed.');

%% Local functions
function Phi = normalizedSectionStiffness(q, theta_n)
    % Input q may be an array. The limit Phi(0)=0 is imposed explicitly.
    Phi = zeros(size(q));
    idx = abs(q) > 1e-12;
    if any(idx(:))
        theta = q(idx).*theta_n;
        Phi(idx) = sectionF(theta)./(q(idx).^3 .* sectionF(theta_n));
    end
end

function F = sectionF(theta)
    % Stable evaluation of F(theta) near theta = 0.
    F = 1.5.*theta - 2.*sin(theta) + 0.25.*sin(2.*theta);
    idx = abs(theta) < 0.05;
    if any(idx(:))
        t = theta(idx);
        F(idx) = t.^5./20 - t.^7./168 + t.^9./2880;
    end
end
