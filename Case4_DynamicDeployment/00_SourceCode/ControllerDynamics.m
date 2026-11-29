% 动力学加载控制器
%
% 该类用于描述动力学分析中的边界条件、外载荷历史、阻尼与求解参数。
% 为简化外力输入，Fext 支持以下几种格式：
%   1) [step, nodeNum, 3] ：每一步、每个节点的三向外力历史；
%   2) [step, 3*nodeNum] ：每一步的全局外力向量历史；
%   3) [nodeNum, 3] ：恒定节点外力，自动在全部时间步复制；
%   4) [m, 4] ：恒定节点力列表 [node, Fx, Fy, Fz]，自动组装并复制。
%
% 若 ori.continuingLoading = 1，则动力学分析从当前构型出发，
% 并默认将 obj.currentAppliedForce 作为基准外力。此时，Fext 被解释为
% “相对于当前已施加外力的附加载荷历史”。

classdef ControllerDynamics  < handle
    properties
        % BCs
        supp
        
        % 是否启用弹性支撑
        nonRigidSupport=0        

        suppElastic
        % a sample input here
        % suppElastic=[1,3,10000;4,3,10000]

        % 绘图开关
        plotOpen = 0
        videoOpen = 1
        videoCropRate = 100
        detailFigOpen = 0
        
        % time increment of each step
        dt
        % the applied load in time history
        Fext
        
        % Rayleigh 阻尼系数
%         alpha = 1e-4
%         beta  = 1e-4
        alpha = 1.0;
        beta  = 5.0e-4;

        % 隐式欧拉 + Newton 迭代参数
        tol = 1e-6
        iterMax = 40
        verbose = false 
        
        % self folding spring time history
        rotTargetAngle

        % 密度信息
        densityPanel
        densityCrease
        
        % 加载步
        step

        % Optional initial velocity field, size [nodeNum, 3]
        initialVelocity=[]
        
        %% Output properties
        % the history of displacement field
        Uhis
        
        % 速度场
        Vhis
        
        % the history of strain energy
        strainEnergyHis        
        
        % The history of nodal forces
        FnodalHis
        
        % The history of bar strain
        barExHis
        
        % The history of bar stress
        barSxHis
        
        % The history of the rotational spring moment
        sprMHis
        
        % The history of the rotational spring rotation
        sprRotHis
        
        % 末步结果，便于 continuingLoading 时传递状态
        finalAppliedForce = []
        finalRotZeroStrain = []
        finalSprZeroStrain = []
        
    end
end