function laminate = CompositeMaterialStiffness()
%COMPOSITEMATERIALSTIFFNESS Build laminate ABD matrices and derived
%equivalent stiffnesses for the TRAC-rod crease laminate.
%
% Output
% ------
% laminate : struct with fields
%     .A, .B, .D   laminate stiffness matrices
%     .Ax, .Ay     effective membrane stiffnesses along x / y
%     .A66         in-plane shear stiffness in the laminate axes
%     .Dx, .Dy     effective bending stiffnesses along x / y
%     .thickness   total laminate thickness
%     .z           ply interface coordinates
%
% Notes
% -----
% The laminate layup is
%   [45 / 90 / 0 / 90 / -45 / -45 / 90 / 0 / 90 / 45]
% from bottom to top.
%
% Unit system: Pa, m.

    %% Material definitions
    matG = struct( ...
        'E1',   22.1e9, ...
        'E2',    3.3e9, ...
        'nu12',  0.20,  ...
        't',    60e-6);     % 厚度扩大2倍
    matG.G12 = matG.E1 / (2 * (1 + matG.nu12));

    matT = struct( ...
        'E1',   92e9, ...
        'E2',    7e9, ...
        'nu12', 0.32, ...
        't',    50e-6);     % 厚度扩大2倍
    matT.G12 = matT.E1 / (2 * (1 + matT.nu12));

    %% Layup definition (bottom -> top)
    thetaDeg = [45, 90, 0, 90, -45, -45, 90, 0, 90, 45];
    matType  = {'G','T','T','T','G','G','T','T','T','G'};
    nPly = numel(thetaDeg);

    plyThickness = zeros(nPly, 1);
    for k = 1:nPly
        if matType{k} == 'G'
            plyThickness(k) = matG.t;
        else
            plyThickness(k) = matT.t;
        end
    end

    totalThickness = sum(plyThickness);
    z = zeros(nPly + 1, 1);
    z(1) = -totalThickness / 2;
    for k = 1:nPly
        z(k + 1) = z(k) + plyThickness(k);
    end

    %% ABD matrices
    A = zeros(3, 3);
    B = zeros(3, 3);
    D = zeros(3, 3);

    for k = 1:nPly
        if matType{k} == 'G'
            mat = matG;
        else
            mat = matT;
        end

        Q  = reducedQ(mat.E1, mat.E2, mat.nu12, mat.G12);
        Qb = transformReducedQ(Q, thetaDeg(k));

        z0 = z(k);
        z1 = z(k + 1);

        A = A + Qb * (z1 - z0);
        B = B + 0.5 * Qb * (z1^2 - z0^2);
        D = D + (1 / 3) * Qb * (z1^3 - z0^3);
    end

    %% Derived effective stiffnesses in laminate axes
    % Rod承受轴力,故Ny=Nxy=0,导出等效的A11(一条自由带在bar方向受单向拉力的等效轴向刚度)
    Ax = A(1,1) - A(1,2)^2 / A(2,2);    % x方向的一维等效拉伸刚度
    Ay = A(2,2) - A(1,2)^2 / A(1,1);    % y方向的一维等效拉伸刚度
    Dx = D(1,1) - D(1,2)^2 / D(2,2);    % x方向的一维等效弯曲刚度
    Dy = D(2,2) - D(1,2)^2 / D(1,1);    % y方向的一维等效弯曲刚度

    laminate = struct();
    laminate.A = A;
    laminate.B = B;
    laminate.D = D;
    laminate.Ax = Ax;
    laminate.Ay = Ay;
    laminate.A66 = A(3,3);
    laminate.Dx = Dx;
    laminate.Dy = Dy;
    laminate.thickness = totalThickness;
    laminate.z = z;
    laminate.thetaDeg = thetaDeg;
    laminate.matType = {matType{:}};
end

function Q = reducedQ(E1, E2, nu12, G12)
    nu21 = nu12 * E2 / E1;
    den = 1 - nu12 * nu21;

    Q11 = E1 / den;
    Q22 = E2 / den;
    Q12 = nu12 * E2 / den;
    Q66 = G12;

    Q = [Q11, Q12, 0; ...
         Q12, Q22, 0; ...
         0,   0,   Q66];
end

function Qbar = transformReducedQ(Q, thetaDeg)
    th = deg2rad(thetaDeg);
    m = cos(th);
    n = sin(th);

    Q11 = Q(1,1);
    Q12 = Q(1,2);
    Q22 = Q(2,2);
    Q66 = Q(3,3);

    Qbar11 = Q11 * m^4 + 2 * (Q12 + 2 * Q66) * m^2 * n^2 + Q22 * n^4;
    Qbar22 = Q11 * n^4 + 2 * (Q12 + 2 * Q66) * m^2 * n^2 + Q22 * m^4;
    Qbar12 = (Q11 + Q22 - 4 * Q66) * m^2 * n^2 + Q12 * (m^4 + n^4);
    Qbar16 = (Q11 - Q12 - 2 * Q66) * m^3 * n - (Q22 - Q12 - 2 * Q66) * m * n^3;
    Qbar26 = (Q11 - Q12 - 2 * Q66) * m * n^3 - (Q22 - Q12 - 2 * Q66) * m^3 * n;
    Qbar66 = (Q11 + Q22 - 2 * Q12 - 2 * Q66) * m^2 * n^2 + Q66 * (m^4 + n^4);

    Qbar = [Qbar11, Qbar12, Qbar16; ...
            Qbar12, Qbar22, Qbar26; ...
            Qbar16, Qbar26, Qbar66];
end
