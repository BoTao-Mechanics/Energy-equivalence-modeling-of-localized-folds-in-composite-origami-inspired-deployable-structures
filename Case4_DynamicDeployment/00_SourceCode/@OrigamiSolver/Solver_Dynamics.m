%% New version
%SOLVER_DYNAMICS 使用隐式欧拉法求解结构动力学响应。
% 输入
%   obj      : OrigamiSolver 对象
%   dynamics : ControllerDynamics 控制器
% 输出
%   U        : 末步位移场，大小 [nodeNum, 3]
%   UHis     : 位移历史，大小 [step, nodeNum, 3]
% 说明
%   1) 采用 backward Euler 离散：
%        v_{n+1} = (u_{n+1}-u_n)/dt
%        a_{n+1} = (v_{n+1}-v_n)/dt
%   2) 每一个时间步内部使用 Newton 迭代求解非线性平衡方程。
%   3) 若 ori.continuingLoading = 1，则从 obj.currentU / currentAppliedForce /
%      currentSprZeroStrain 出发，结构能够保留前序加载后储存的应变能。

% function [U, UHis] = Solver_Dynamics(obj, dynamics)
% 
%     % Basic dimensions and controller defaults
%     Fext = dynamics.Fext;
%     step = size(Fext, 1);
%     newNodeNum = size(obj.currentU, 1);
%     totalDof = 3 * newNodeNum;
% 
%     supp = dynamics.supp;
%     nonRigidSupport = dynamics.nonRigidSupport;
%     suppElastic = defaultIfEmpty(dynamics.suppElastic, []);
%     dt = dynamics.dt;
%     alpha = dynamics.alpha;
%     beta = dynamics.beta;
%     tol = dynamics.tol;
%     iterMax = dynamics.iterMax;
%     verbose = defaultIfEmpty(fetchProperty(dynamics, 'verbose'), false);
% 
%     rotTargetAngle = fetchProperty(dynamics, 'rotTargetAngle');
%     if isempty(rotTargetAngle)
%         rotTargetAngle = repmat(obj.currentRotZeroStrain(:).', step, 1);
%     end
% 
%     initialVelocity = fetchProperty(dynamics, 'initialVelocity');
%     if isempty(initialVelocity)
%         Vn = zeros(newNodeNum, 3);
%     else
%         Vn = initialVelocity;
%     end
% 
%     %% Storage
%     UHis = zeros(step + 1, newNodeNum, 3);
%     VHis = zeros(step + 1, newNodeNum, 3);
%     AHis = zeros(step + 1, newNodeNum, 3);
% 
%     UHis(1,:,:) = obj.currentU;
%     VHis(1,:,:) = Vn;
% 
%     dynamics.FnodalHis = zeros(step, newNodeNum, 3);
%     dynamics.barSxHis = zeros(step, numel(obj.barLength));
%     dynamics.barExHis = zeros(step, numel(obj.barLength));
%     dynamics.sprMHis = zeros(step, numel(obj.barLength));
%     dynamics.sprRotHis = zeros(step, numel(obj.barLength));
%     dynamics.strainEnergyHis = zeros(step, 4);
% 
%     %% Mass matrix
%     if isequal(obj.nodalMass, 0) || isempty(obj.nodalMass)
%         obj.nodalMass = buildNodalMassVector(obj);
%     end
%     Mass = spdiags(repelem(obj.nodalMass(:), 3), 0, totalDof, totalDof);
% 
%     baseAppliedForce = zeros(totalDof, 1);
%     if ~isempty(obj.currentAppliedForce)
%         baseAppliedForce = reshape(obj.currentAppliedForce.', [], 1);
%     end
% 
%     %% Time stepping
%     Un = obj.currentU;
%     unVec = reshape(Un.', [], 1);
%     vnVec = reshape(Vn.', [], 1);
%     
%     % 时间循环
%     for n = 1:step
%         targetSprZeroStrain = obj.Mesh_CalculateZeroStrainFolding(rotTargetAngle(n,:));
%         externalStep = baseAppliedForce + reshape(squeeze(Fext(n,:,:)).', [], 1);
% 
%         % Backward-Euler predictor
%         uTrial = unVec + dt * vnVec;
%         UtrialField = reshape(uTrial, 3, []).';
%         
%         % 牛顿迭代循环
%         converged = false;
%         for iter = 1:iterMax
%             [internalForce, tangentK, state] = assembleInternalState(obj, UtrialField, targetSprZeroStrain);
% 
%             dampingMat = alpha * Mass + beta * tangentK;
%             velocityVec = (uTrial - unVec) / dt;
%             accelVec = (uTrial - unVec - dt * vnVec) / dt^2;
% 
%             residual = Mass * accelVec + dampingMat * velocityVec + internalForce - externalStep;
%             jacobian = (1 / dt^2 + alpha / dt) * Mass + (1 + beta / dt) * tangentK;
% 
%             [jacobian, residual] = obj.Solver_ModKforSupp( ...
%                 jacobian, supp, residual, nonRigidSupport, suppElastic, UtrialField);
%             jacobian = sparse(jacobian);
% 
%             deltaU = -jacobian \ residual;
%             uTrial = uTrial + deltaU;
%             UtrialField = reshape(uTrial, 3, []).';
%             
%             relResidual = norm(residual);
%             finalResNorm = relResidual;
%             finalIter = iter;
%             
%             if relResidual < tol
%                 converged = true;
%                 break;
%             end
%         end
% 
%         if ~converged && verbose
%             fprintf('Implicit Euler did not fully converge at step %d (residual %.3e).\n', n, relResidual);
%         end
% 
%         % Re-evaluate at converged state for storage
%         [internalForce, tangentK, state] = assembleInternalState(obj, UtrialField, targetSprZeroStrain); %#ok<ASGLU>
%         dampingMat = alpha * Mass + beta * tangentK;
%         velocityVec = (uTrial - unVec) / dt;
%         accelVec = (uTrial - unVec - dt * vnVec) / dt^2;
% 
%         dynamics.FnodalHis(n,:,:) = reshape(internalForce, 3, []).';
%         dynamics.barSxHis(n,:) = state.Nbar(:).';
%         dynamics.barExHis(n,:) = state.Ex(:).';
%         dynamics.sprMHis(n,:) = state.Mspr(:).';
%         dynamics.sprRotHis(n,:) = state.theta(:).';
%         dynamics.strainEnergyHis(n,:) = computeStrainEnergy(obj, state, targetSprZeroStrain);
% 
%         UHis(n + 1,:,:) = UtrialField;
%         VHis(n + 1,:,:) = reshape(velocityVec, 3, []).';
%         AHis(n + 1,:,:) = reshape(accelVec, 3, []).';
% 
%         unVec = uTrial;
%         vnVec = velocityVec;
%         Un = UtrialField;
% 
%         if mod(n, step/100) == 0 || n == step
% %             fprintf('Implicit Euler step %d / %d finished.\n', n, step);
%             fprintf('Dynamics step %d/%d finished: Newton iter = %d, residual = %.3e\n', ...
%                 n, step, finalIter, finalResNorm);
%         end
%     end
% 
%     %% Update object and controller histories
%     U = Un;
%     obj.currentU = U;
%     obj.currentSprZeroStrain = targetSprZeroStrain;
%     if ~isempty(rotTargetAngle)
%         obj.currentRotZeroStrain = rotTargetAngle(end,:).';
%     end
% 
%     dynamics.Uhis = UHis;
%     dynamics.Vhis = VHis;
% end
% 
% %% ---------------------------------------------------------------------
% function [internalForce, tangentK, state] = assembleInternalState(obj, Ufield, targetSprZeroStrain)
%     state.Ex = obj.Bar_Strain(Ufield, obj.newNode, obj.barArea, obj.barConnect, obj.barLength);
%     state.theta = obj.Spr_Theta(Ufield, obj.sprIJKL, obj.newNode);
%     [state.Nbar, state.Cbar] = obj.Bar_Cons(state.Ex);
%     [state.Mspr, state.sprKadj] = obj.Spr_Cons( ...
%         targetSprZeroStrain, state.theta, obj.sprK, obj.creaseRef, ...
%         obj.oldCreaseNum, obj.panelInnerBarStart, obj.sprIJKL, ...
%         obj.newNode, Ufield, obj.compliantCreaseOpen);
% 
%     Kbar = obj.Bar_GlobalStiffAssemble(Ufield, state.Nbar, state.Cbar, obj.barLength, obj.barConnect, obj.newNode);
%     Tbar = obj.Bar_GlobalForce(Ufield, state.Nbar, state.Cbar, obj.barLength, obj.barConnect, obj.newNode);
%     Kspr = obj.Spr_GlobalStiffAssemble(Ufield, state.Mspr, obj.sprIJKL, state.sprKadj, obj.newNode);
%     Tspr = obj.Spr_GlobalForce(Ufield, state.Mspr, obj.sprIJKL, state.sprKadj, obj.newNode);
% 
%     if obj.contactOpen == 1
%         [Tcontact, Kcontact] = obj.Contact_AssembleForceStiffness( ...
%             obj.panel0, obj.newNode2OldNode, obj.newNode, Ufield, obj.ke, ...
%             obj.d0edge, obj.d0center, obj.centerNodeStart, obj.compliantCreaseOpen);
%         internalForce = Tbar + Tspr + Tcontact;
%         tangentK = Kbar + Kspr + Kcontact;
%     else
%         internalForce = Tbar + Tspr;
%         tangentK = Kbar + Kspr;
%     end
% end
% 
% %% ---------------------------------------------------------------------
% function energy = computeStrainEnergy(obj, state, targetSprZeroStrain)
%     energy = zeros(1, 4);
%     N = numel(state.theta);
% 
%     for j = 1:N
%         if obj.barType(j) == 5
%             energy(2) = energy(2) + 0.5 * obj.sprK(j) * (targetSprZeroStrain(j) - state.theta(j))^2;
%             energy(3) = energy(3) + 0.5 * obj.barAxialRigidity(j) * state.Ex(j)^2 * obj.barLength(j);
%         elseif obj.barType(j) == 1
%             energy(1) = energy(1) + 0.5 * obj.sprK(j) * (targetSprZeroStrain(j) - state.theta(j))^2;
%             energy(3) = energy(3) + 0.5 * obj.barAxialRigidity(j) * state.Ex(j)^2 * obj.barLength(j);
%         elseif obj.barType(j) == obj.carbonBarType
%             % Homogeneous carbon connector bar: axial energy only.
%             energy(4) = energy(4) + 0.5 * obj.barAxialRigidity(j) * state.Ex(j)^2 * obj.barLength(j);
%         else
%             if obj.sprIJKL(j,1) ~= 0
%                 energy(1) = energy(1) + 0.5 * obj.sprK(j) * (targetSprZeroStrain(j) - state.theta(j))^2;
%             end
%             energy(4) = energy(4) + 0.5 * obj.barAxialRigidity(j) * state.Ex(j)^2 * obj.barLength(j);
%         end
%     end
% end
% 
% %% ---------------------------------------------------------------------
% function nodalMass = buildNodalMassVector(obj)
%     newNodeNum = size(obj.newNode, 1);
%     nodalMass = zeros(newNodeNum, 1);
% 
%     densityPanel = defaultIfEmpty(obj.densityPanel, 0);
%     if densityPanel <= 0 || isempty(obj.newPanel)
%         return;
%     end
% 
%     oldPanelMap = fetchNewPanelToOldPanel(obj);
% 
%     for p = 1:numel(obj.newPanel)
%         nodes = obj.newPanel{p};
%         if numel(nodes) < 3
%             continue;
%         end
% 
%         oldPanelId = oldPanelMap(p);
%         thickness = obj.panelThickVec(oldPanelId);
%         coords = obj.newNode(nodes, :);
% 
%         p0 = coords(1, :);
%         n0 = nodes(1);
%         for j = 2:numel(nodes)-1
%             triNodes = [n0, nodes(j), nodes(j + 1)];
%             triArea = 0.5 * norm(cross(coords(j, :) - p0, coords(j + 1, :) - p0));
%             triMass = densityPanel * thickness * triArea;
%             nodalMass(triNodes) = nodalMass(triNodes) + triMass / 3;
%         end
%     end
% end
% 
% function values = fetchNewPanelToOldPanel(obj)
%     if ~isempty(obj.newPanel2OldPanel)
%         values = obj.newPanel2OldPanel(:);
%     else
%         values = (1:numel(obj.newPanel)).';
%     end
% end
% 
% function value = fetchProperty(obj, name)
%     if isprop(obj, name)
%         value = obj.(name);
%     else
%         value = [];
%     end
% end
% 
% function value = defaultIfEmpty(value, defaultValue)
%     if isempty(value)
%         value = defaultValue;
%     end
% end


%% Old version 显示迭代计算
function [U,UHis]=Solver_Dynamics(obj,dynamics)

    % BCs
    supp=dynamics.supp;
    % if elastic support is used
    nonRigidSupport=dynamics.nonRigidSupport;
    % setup of elastic support
    suppElastic=dynamics.suppElastic;

    dt=dynamics.dt;
    % external loading forces
    Fext=dynamics.Fext;
    
    
    % total number of time steps
    A=size(Fext);
    step=A(1);
    nodeNum=A(2);
    % adjust the size of Fext
    Fext0=zeros(1,nodeNum,3);
    Fext=cat(1,Fext0,Fext);
    % vector of every time step
%     TimeVec=(1:step)*dt;

    % Set up storage    
    U=obj.currentU;
    A=size(U);
    newNodeNum=A(1);    
    A=size(obj.sprK);
    barNum=A(1);
    
    dynamics.FnodalHis=zeros(step,newNodeNum,3);
    dynamics.barSxHis=zeros(step,barNum);
    dynamics.barExHis=zeros(step,barNum);
    dynamics.sprMHis=zeros(step,barNum);
    dynamics.sprRotHis=zeros(step,barNum);
    strainEnergy=zeros(step,4);
        
    UHis=zeros(step+1,newNodeNum,3);
    VHis=UHis;
    
    V0=zeros(size(obj.currentU));
    
    UHis(1,:,:)=obj.currentU;
    VHis(1,:,:)=V0;
    
    % The static load previouslly applied
    currentAppliedForce=zeros(3*newNodeNum,1);    
%     for i=1:newNodeNum
%         currentAppliedForce(3*(i-1)+1:3*i) = obj.currentAppliedForce(i,:);
%     end  
   
    % Set up the mass matrix of the system
    if obj.nodalMass==0
        obj.nodalMass=obj.Dynamic_MassVector();    
    end

    NodalMass=obj.nodalMass;    
    Mass=diag(3*newNodeNum);    
    for i=1:newNodeNum
       Mass(3*(i-1)+1,3*(i-1)+1)=NodalMass(i); 
       Mass(3*(i-1)+2,3*(i-1)+2)=NodalMass(i); 
       Mass(3*(i-1)+3,3*(i-1)+3)=NodalMass(i); 
    end
    %Mass=obj.Dynamic_ModMforSupp(Mass,supp);
    %Mass=sparse(Mass);

    
    % Implement the explicit solver
    for i=1:step
        
        targetSprZeroStrain=obj.Mesh_CalculateZeroStrainFolding(...
        squeeze(dynamics.rotTargetAngle(i,:)));
        
        % First, assemble the stiff ness matrix and the internal forces
        [Ex]=obj.Bar_Strain(squeeze(UHis(i,:,:)),obj.newNode,...
            obj.barArea,obj.barConnect,obj.barLength);
        [theta]=obj.Spr_Theta(squeeze(UHis(i,:,:)),...
            obj.sprIJKL,obj.newNode);
        [Nbar,Cbar]=obj.Bar_Cons(Ex);
        [M,sprKadj]=obj.Spr_Cons(targetSprZeroStrain,theta,...
            obj.sprK,obj.creaseRef,obj.oldCreaseNum,...
            obj.panelInnerBarStart,obj.sprIJKL,obj.newNode,...
            squeeze(UHis(i,:,:)),obj.compliantCreaseOpen);
        [Kbar]=obj.Bar_GlobalStiffAssemble(squeeze(UHis(i,:,:)), ...
            Nbar,Cbar,obj.barLength,obj.barConnect,obj.newNode);
        [Tbar]=obj.Bar_GlobalForce(squeeze(UHis(i,:,:)),Nbar,Cbar,...
            obj.barLength,obj.barConnect,obj.newNode);
        [Kspr]=obj.Spr_GlobalStiffAssemble(squeeze(UHis(i,:,:)),M,obj.sprIJKL,...
            sprKadj,obj.newNode);
        [Tspr]=obj.Spr_GlobalForce(squeeze(UHis(i,:,:)),M,obj.sprIJKL,...
            sprKadj,obj.newNode);

        if obj.contactOpen==1
            [Tcontact,Kcontact]=obj.Contact_AssembleForceStiffness(...
                obj.panel0,obj.newNode2OldNode,obj.newNode,...
                squeeze(UHis(i,:,:)),obj.ke,obj.d0edge,obj.d0center,...
                obj.centerNodeStart,obj.compliantCreaseOpen);
            T=Tbar+Tspr+Tcontact;
            K=Kbar+Kspr+Kcontact; 
        else
            T=Tbar+Tspr;
            K=Kbar+Kspr;   
        end
        
        % Store the loading history
        dynamics.FnodalHis(i,:,:)=reshape(T,newNodeNum,3);
        dynamics.barSxHis(i,:)=Nbar;
        dynamics.barExHis(i,:)=Ex;
        dynamics.sprMHis(i,:)=M;
        dynamics.sprRotHis(i,:)=theta;

        % Both the internal forces and the stiffness matrix is edited to
        % consider the support information
        [K,T]=obj.Solver_ModKforSupp(K,supp,T,...
            nonRigidSupport,suppElastic,UHis(i,:,:));
        K=sparse(K);

        [K,Fexti]=obj.Solver_ModKforSupp(K,supp,...
            reshape(squeeze(Fext(i,:,:))',[3*newNodeNum,1]),...
            nonRigidSupport,suppElastic,UHis(i,:,:));
        [K,Fexti1]=obj.Solver_ModKforSupp(K,supp,...
            reshape(squeeze(Fext(i+1,:,:))',[3*newNodeNum,1]),...
            nonRigidSupport,suppElastic,UHis(i,:,:));
        
        [K,Vhisi]=obj.Solver_ModKforSupp(K,supp,...
            reshape(squeeze(VHis(i,:,:))',[3*newNodeNum,1]),...
            nonRigidSupport,suppElastic,UHis(i,:,:));
        [K,Uhisi]=obj.Solver_ModKforSupp(K,supp,...
            reshape(squeeze(UHis(i,:,:))',[3*newNodeNum,1]),...
            nonRigidSupport,suppElastic,UHis(i,:,:));

            
        % Set up the damping matrix
        alpha=dynamics.alpha;
        beta=dynamics.beta;
        DampMat=alpha*Mass+beta*K;
        
        
        % Solve the acceleration
        UDotDot_i=Mass\(Fexti-DampMat*Vhisi-T);
        
        Kadjust=K+2/dt*DampMat+4/dt/dt*Mass;
        dP_adjust=(Fexti1-Fexti)+2*DampMat*Vhisi...
            +Mass*(4/dt*Vhisi+2*UDotDot_i);
        
        Uhisi1=Kadjust\dP_adjust+Uhisi;
        
        Vhisi1=2/dt*(Uhisi1-Uhisi)-Vhisi;
        
        UHis(i+1,:,:)=reshape(Uhisi1,[3,newNodeNum])';
        VHis(i+1,:,:)=reshape(Vhisi1,[3,newNodeNum])';
        
        if rem(i,50)==0
            fprintf('finish solving %d step \n',i);
        end
        
        % Calculate strain energy in the system
        A=size(theta);
        N=A(1);
        for j=1:N
            if obj.barType(j)==5
                strainEnergy(i,2)=strainEnergy(i,2)+...
                    0.5*obj.sprK(j)*(obj.currentSprZeroStrain(j)-theta(j))^2;
                strainEnergy(i,3)=strainEnergy(i,3)+...
                    0.5*obj.barAxialRigidity(j)*(Ex(j))^2*obj.barLength(j);
            elseif  obj.barType(j)==1
                strainEnergy(i,1)=strainEnergy(i,1)+...
                    0.5*obj.sprK(j)*(obj.currentSprZeroStrain(j)-theta(j))^2;
                strainEnergy(i,3)=strainEnergy(i,3)+...
                    0.5*obj.barAxialRigidity(j)*(Ex(j))^2*obj.barLength(j);
            else
                if obj.sprIJKL(j,1)==0
                else
                    strainEnergy(i,1)=strainEnergy(i,1)+...
                        0.5*obj.sprK(j)*(obj.currentSprZeroStrain(j)-theta(j))^2;
                end
                strainEnergy(i,4)=strainEnergy(i,4)+...
                    0.5*obj.barAxialRigidity(j)*(Ex(j))^2*obj.barLength(j);
            end         
        end
        
    end
    
    dynamics.strainEnergyHis=strainEnergy;
    U=squeeze(UHis(step,:,:));
    dynamics.Uhis=UHis(1:step,:,:);

    obj.currentRotZeroStrain=dynamics.rotTargetAngle(step,:);
    obj.currentSprZeroStrain=targetSprZeroStrain;

end