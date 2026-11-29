%% Case 1: TRAC-rod loading with equivalent bar-and-hinge stiffness
% Unit system: m, N, Pa
% This code generates the results presented in Section 5.2 of the IJSS paper

clear all; clc; close all;

addpath(genpath(fullfile(fileparts(mfilename('fullpath')), '00_SourceCode')));

%% 1) Build solver and geometry
ori = OrigamiSolver();                  % contain all variables
ori = configureGeometry(ori);

%% thickness of panel and crease
% ori.creaseThickness = 0.57e-3;
Bn = 2.718; Bf = 0.0394;
ori.creaseThickness = 270e-6;
ori.panelThickness = ori.creaseThickness * (Bn/Bf)^1/3;

ori = configureBaseMaterialOptions(ori);

%% 2) Detect creases and assign equivalent TRAC-rod stiffness
ori.Mesh_AnalyzeOriginalPattern();
laminate = CompositeMaterialStiffness();
ori = assignEquivalentCreaseStiffness(ori, laminate);

%% 3) Mesh the pattern
ori.Mesh_Mesh();

% Quick geometry check
ori.Plot_UnmeshedOrigami(); view(2);
ori.Plot_MeshedOrigami(); view(2);

%% 4) Loading setup
ori.continuingLoading=0;
nr = buildLoadingController(ori);
ori.loadingController = {{'NR', nr}};
% ---------------------------------------- Solver
ori.Solver_Solve();
% ori.Plot_DeformedHis(ori.newNode, nr.Uhis);

% xlim([-0.001 0.5001])
% ylim([-0.001 0.03])
% zlim([-0.001 0.005])
% axis off
%% 5) Compute the rotational angle [后处理]
% Node6=zeros(1,3);
% Node6(:,1) = ori.newNode(6,1) + nr.Uhis(10,6,1);
% Node6(1,2) = ori.newNode(6,2) + nr.Uhis(10,6,2);
% Node6(1,3) = ori.newNode(6,3) + nr.Uhis(10,6,3);
% Node9 = ori.newNode(9,:);
% dx = Node6(1,1)-Node9(1,1);
% dz = Node6(1,3)-Node9(1,3);
% theta = rad2deg(atan(abs(dz)/abs(dx)))

%% ---------------------------------------------------------------------
function ori = configureGeometry(ori)
    ori.viewAngle1 = 45;
    ori.viewAngle2 = 45;
    ori.displayRange = 0.6;
    ori.displayRangeRatio = 0.1;

    % Original nodes 175
    ori.node0 = 0.001*[ ...
        0.000, 0.00, 0.0; ...
        175.0, 0.00, 0.0; ...
        500.0, 0.00, 0.0; ...
        0.000, 27.7, 0.0; ...
        175.0, 27.7, 0.0; ...
        500.0, 27.7, 0.0];

    % Original panels
    ori.panel0 = { ...
        [1 2 5 4], ...
        [2 3 6 5]};

end

function ori = configureBaseMaterialOptions(ori)

    ori.panelPoisson = 0.3;
    ori.creasePoisson = 0.3;

    ori.panelW = 325e-3;
    
    % Geometric thickness data used in panel formulas
    ori.panelThickVec = ori.panelThickness * ones(numel(ori.panel0), 1);

    % Compliant crease model options
    ori.compliantCreaseOpen = 1;
    
    ori.diagonalRate = 4;
end

function ori = assignEquivalentCreaseStiffness(ori, laminate)
    % Use equivalent stiffness directly, instead of introducing E_ref.
    ori.useEquivalentCreaseStiffness = true;
    ori.creaseAxialStiffnessX = laminate.Ax;   % [N/m]一维等效拉伸刚度
    ori.creaseShearStiffness = laminate.A66;   % [N/m]
    ori.creaseBendingStiffnessX = laminate.Dx; % [N*m]
    
    ori.LaminateA = laminate.A;                 % 复材面内拉伸参数
    ori.LaminateD = laminate.D;                 % 复材面外变形参数
    
    % creaseWidth:等效折痕宽度--非常重要的参数Weq
    % beta = 0.025, Lp=100mm, Lf=2.0mm; Lf+2*Lp*Coeff.
    creaseWidth = 16.03e-3;
    ori.creaseWidthVec = creaseWidth * ones(ori.oldCreaseNum, 1);
    ori.creaseThickVec = ori.creaseThickness * ones(ori.oldCreaseNum, 1);
end

function nr = buildLoadingController(ori)
    nr = ControllerNRLoading();

    nr.supp = [ ...
        1, 1, 1, 1; ...
        2, 1, 1, 1; ...
        3, 1, 1, 1; ...
        4, 1, 1, 1; ...
        9, 1, 1, 1; ...
       11, 1, 1, 1; ...
       10, 1, 1, 1];

    nr.nonRigidSupport = 0;
    
    ForceAbaqus=0.82;
    nr.load = [ ...
        6, 0.0, 0.0, ForceAbaqus/2.0; ...
        7, 0.0, 0.0, ForceAbaqus/2.0];

    nr.increStep = 10;
    nr.tol = 1e-5;
    nr.iterMax = 80;
    nr.videoOpen = 0;
end
