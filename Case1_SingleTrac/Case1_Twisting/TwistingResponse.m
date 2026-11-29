%% Natural TRAC torsion test (composite N5B8 bar-and-hinge)
% Pure longitudinal-axis torque, NOT the previous two-node bending load.
% The code is used to generate the Fig. 8
% Unit system: m, N, Pa

clear all; clc; close all;

addpath(genpath(fullfile(fileparts(mfilename('fullpath')), '00_SourceCode')));

%% 1) Build solver and geometry
ori = OrigamiSolver();                  % contain all variables
ori = configureGeometry(ori);

%% thickness of panel and crease
% ori.creaseThickness = 0.57e-3;
Bn = 2.718; Bf = 0.0394;
ori.creaseThickness = 270e-6;
% ori.panelThickness = ori.creaseThickness * (Bn/Bf)^1/3;
ori.panelThickness = ori.creaseThickness;
ori = configureBaseMaterialOptions(ori);

%% 2) Detect creases and assign equivalent TRAC-rod stiffness
ori.Mesh_AnalyzeOriginalPattern();
laminate = CompositeMaterialStiffness();
% Reference modulus is used ONLY to populate the compatibility barArea
% values.  Actual bar forces use the directly assigned barAxialRigidity.
ori.panelE = laminate.Ax / laminate.thickness;
ori.creaseE = ori.panelE;
ori = assignEquivalentCreaseStiffness(ori, laminate);

% Two independently specified physical rigidities of the natural TRAC.
% GJn uses five-ply curved flanges + fully bonded ten-ply seam and the
% open-section/free-warping thin-wall approximation, NOT an empirical eta.
% Replace laminate.GJn with a measured Abaqus value once available.
ori.naturalTRACTorsionOpen = true;

% 替换为Abaqus的GJ
% ori.naturalTRACGJ = 1.0*laminate.GJn;   % [N*m^2]
ori.naturalTRACGJ = 7.6743e-04;   % [N*m^2]
ori.naturalTRACBn = Bn;             % [N*m^2]
ori.naturalTRACAxis = [1 0 0];
ori.naturalTRACTransverse = [0 1 0];

%% 3) Mesh the pattern
ori.Mesh_Mesh();

% Quick geometry check
% Visualization is optional for headless/static analysis.
% ori.Plot_UnmeshedOrigami(); view(2);
% ori.Plot_MeshedOrigami(); view(2);

%% 4) Loading setup
ori.continuingLoading=0;
nr = buildLoadingController(ori);
ori.loadingController = {{'NR', nr}};
% ---------------------------------------- Solver
ori.Solver_Solve();
ori.Plot_DeformedHis(ori.newNode, nr.Uhis);
% Output torque-twist curve and apparent axial GJ from end-node rotation.
Postprocess_Natural_TRAC_Torsion(ori,nr);

%% ---------------------------------------------------------------------
function ori = configureGeometry(ori)
    ori.viewAngle1 = 45;
    ori.viewAngle2 = 45;
    ori.displayRange = 0.3;
    ori.displayRangeRatio = 0.1;

%     % Original nodes 计算含局部折痕的弯曲
%     ori.node0 = 0.0005*[ ...
%         0.000, 0.00, 0.0; ...
%         175.00, 0.00, 0.0; ...
%         500.0, 0.00, 0.0; ...
%         0.000, 27.7, 0.0; ...
%         175.00, 27.7, 0.0; ...
%         500.0, 27.7, 0.0];
%     % Original panels
%     ori.panel0 = { ...
%         [1 2 5 4], ...
%         [2 3 6 5]};

    % Original nodes 计算不含局部折痕的扭转
    ori.node0 = 0.0005*[ ...
        0.000, 0.00, 0.0; ...
        25.000, 0.00, 0.0; ...
        100.0, 0.00, 0.0; ...
        200.0, 0.00, 0.0; ...
        300.0, 0.00, 0.0; ...
        400.0, 0.00, 0.0; ...
        500.0, 0.00, 0.0; ...
        0.000, 27.7, 0.0; ...
        25.000, 27.7, 0.0; ...
        100.0, 27.7, 0.0; ...
        200.0, 27.7, 0.0; ...
        300.0, 27.7, 0.0; ...
        400.0, 27.7, 0.0; ...
        500.0, 27.7, 0.0];
    % Original panels
    ori.panel0 = { ...
        [1 2 9 8], ...
        [2 3 10 9], ...
        [3 4 11 10], ...
        [4 5 12 11], ...
        [5 6 13 12], ...
        [6 7 14 13]};

    % Original nodes 计算含局部折痕的扭转
%     ori.node0 = 0.0005*[ ...
%         0.000, 0.00, 0.0; ...
%         100.0, 0.00, 0.0; ...
%         200.0, 0.00, 0.0; ...
%         300.0, 0.00, 0.0;...
%         400.0, 0.00, 0.0;...
%         500.0, 0.00, 0.0;...
%         0.000, 27.7, 0.0; ...
%         100.0, 27.7, 0.0; ...
%         200.0, 27.7, 0.0; ...
%         300.0, 27.7, 0.0;...
%         400.0, 27.7, 0.0;...
%         500.0, 27.7, 0.0];
%     % Original panels
%     ori.panel0 = { ...
%         [1 2 8 7], ...
%         [2 3 9 8], ...
%         [3 4 10 9], ...
%         [4 5 11 10], ...
%         [5 6 12 11]};

end

function ori = configureBaseMaterialOptions(ori)

    ori.panelPoisson = 0.3;
    ori.creasePoisson = 0.3;

    ori.panelW = 325e-3;
    % Geometric thickness data used in panel formulas
    ori.panelThickVec = ori.panelThickness * ones(numel(ori.panel0), 1);

    % Compliant crease model options
    ori.compliantCreaseOpen = 0;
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
% 纯扭转施加的逻辑
    nr=ControllerNRLoading();
    
    % 轴线方向[1,0,0]
    a=ori.naturalTRACAxis(:); 
    % 横向方向[0,1,0]
    t=ori.naturalTRACTransverse(:);
    a=a/norm(a); 
    t=t-(a'*t)*a; 
    t=t/norm(t);
    % 节点投影到轴向,横向
    axial=ori.newNode*a; 
    transverse=ori.newNode*t;
    L=max(axial)-min(axial);
    edgeTol=1e-8*L;
    
    % 左/右边界节点
    left=find(abs(axial-min(axial))<edgeTol);
    right=find(abs(axial-max(axial))<edgeTol);
    % Left edge is fixed for translations.  The remaining rigid rotation
    % about the transverse axis is removed by fixing z at the center of
    % the first panel, which is on the pure-twist zero-displacement line.
    % This is an anti-rigid-mode point restraint, NOT a warping constraint.
    
    % 边界条件
    anchor=ori.centerNodeStart+1;
%     nr.supp=[left(:),ones(numel(left),3);
%         2,1,1,1;
%         3,1,1,1];
    nr.supp=[left(:),ones(numel(left),3);
            anchor, 0, 0, 1];
    nr.nonRigidSupport=0;
    nr.suppElastic=zeros(0,3);

    % Equal and opposite transverse-to-plane forces produce a PURE torque
    % about the beam axis X; no transverse resultant or bending moment.
    torqueFinal = -0.5e-3;  % [N*m], small-twist verification case
    % 右端两节点的横向坐标
    r=transverse(right); 
    % 坐标原点移动到右截面圆心
    r=r-mean(r);
    if sum(r.^2)<eps
        error('End nodes have no transverse lever arm.');
    end
    
    nr.increStep=20;
    fPerStep=torqueFinal/nr.increStep * r/sum(r.^2);
    nr.load=[right(:), zeros(numel(right),2),fPerStep];
    nr.tol=1e-9;
    nr.iterMax=80;
    nr.videoOpen=0;
    nr.plotOpen=0;
    nr.detailFigOpen=0;
end
