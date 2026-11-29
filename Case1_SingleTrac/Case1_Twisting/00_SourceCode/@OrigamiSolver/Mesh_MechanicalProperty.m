%% Calculate equivalent mechanical properties of the origami model
%
% This routine assigns bar axial rigidities and hinge stiffnesses after the
% geometry has been meshed. Two parameterization modes are supported:
%   1) legacy isotropic formulas based on E and equivalent areas;
%   2) direct equivalent-stiffness formulas for the compliant crease, where
%      the laminate response enters through A_x, A_66 and D_x.
%
% Outputs written to the solver object
% -----------------------------------
%   obj.barArea          : retained for backwards compatibility / plotting
%   obj.barAxialRigidity : equivalent axial rigidity (EA) for each bar
%   obj.sprK             : total rotational spring stiffness of each hinge
%   obj.currentSprZeroStrain : spring rest angle after crease splitting

function Mesh_MechanicalProperty(obj)
    barNum = numel(obj.barLength);
    oldPanelNum = numel(obj.panel0);

    barArea = zeros(barNum, 1);
    barEA = zeros(barNum, 1);
    sprK = zeros(barNum, 1);
    sprZeroStrain = pi * ones(barNum, 1);

    if obj.compliantCreaseOpen == 1
        [barArea,barEA,sprK,sprZeroStrain] = assignCompliantCreaseProperties( ...
            obj,barArea,barEA,sprK,sprZeroStrain);
        [barArea,barEA,sprK] = assignCompositePanelProperties( ...
            obj,oldPanelNum,barArea,barEA,sprK);

        if obj.naturalTRACTorsionOpen
            sprK = assignUnifiedCompliantTRACTorsion(obj,sprK);
        end
    else
        if obj.naturalTRACTorsionOpen
            [barArea,barEA,sprK] = assignNaturalTRACCompositeProperties( ...
                obj,oldPanelNum,barArea,barEA,sprK);
        else
            [barArea,barEA,sprK,sprZeroStrain] = ...
                assignConcentratedHingeProperties(obj,oldPanelNum, ...
                barArea,barEA,sprK,sprZeroStrain);
        end
    end

    obj.barArea = barArea;
    obj.barAxialRigidity = barEA;
    obj.sprK = sprK;
    obj.currentSprZeroStrain = sprZeroStrain;
end

%% ---------------------------------------------------------------------
function [barArea, barEA, sprK, sprZeroStrain] = assignCompliantCreaseProperties( ...
    obj, barArea, barEA, sprK, sprZeroStrain)

    for i = 1:obj.oldCreaseNum
        if obj.oldCreaseType(i) <= 1
            continue;
        end
        
        % 宽度,厚度对crease的影响极大,该数值很敏感
        creaseWidth = obj.creaseWidthVec(i);
        creaseThickness = obj.creaseThickVec(i);
        creaseLength = obj.barLength(obj.creaseRef(i, 1));
        theta0 = obj.currentRotZeroStrain(i);

        if obj.useEquivalentCreaseStiffness
            EA1 = calculateEA1Equivalent(creaseLength, obj.creaseAxialStiffnessX);
            EA2 = calculateEA2Equivalent(creaseLength, creaseWidth, obj.creaseShearStiffness);
            EA3 = EA2;
            a1 = equivalentAreaFromEA(EA1, obj.creaseE);
            a2 = equivalentAreaFromEA(EA2, obj.creaseE);
            a3 = equivalentAreaFromEA(EA3, obj.creaseE);
            % 局部折痕区域的弯曲刚度等效
            kSpr1= calculateKspr1Equivalent(obj.creaseBendingStiffnessX, creaseWidth, creaseLength);
            if obj.naturalTRACTorsionOpen
                kSpr2 = 0;
            else
                kSpr2 = calculateCompositePanelDiagonalLineStiffness(obj);
            end
        else
            % 均质材料-先计算面积,后计算刚度
            a1 = calculateA1Legacy(creaseLength, creaseThickness, obj.creasePoisson);
            a2 = calculateA2Legacy(creaseLength, creaseWidth, creaseThickness, obj.creasePoisson);
            a3 = a2;
            EA1 = obj.creaseE * a1;
            EA2 = obj.creaseE * a2;
            EA3 = obj.creaseE * a3;
            kSpr1 = calculateKspr1Legacy(obj.creaseE, creaseThickness, creaseWidth);
            kSpr2 = calculateKspr2Legacy(obj.creaseE, creaseThickness, creaseWidth, obj.diagonalRate);
        end

        % Horizontal bending springs
        horizSpringIds = [obj.creaseRef(i,1), obj.creaseRef(i,2), obj.creaseRef(i,5), obj.creaseRef(i,6)];
        sprK(horizSpringIds) = obj.barLength(horizSpringIds) .* kSpr1;

        % Diagonal torsional springs
        diagSpringIds = [obj.creaseRef(i,3), obj.creaseRef(i,4), obj.creaseRef(i,7), obj.creaseRef(i,8)];
        
        sprK(diagSpringIds) = obj.barLength(diagSpringIds) .* kSpr2;

        % A1 bars
        a1Ids = [obj.creaseRef(i,3) - 1, obj.creaseRef(i,4) + 1, ...
                 obj.creaseRef(i,7) - 1, obj.creaseRef(i,8) + 1];
        barArea(a1Ids) = a1;
        barEA(a1Ids) = EA1;

        % A2 bars
        a2Ids = diagSpringIds;
        barArea(a2Ids) = a2;
        barEA(a2Ids) = EA2;

        % A3 bars
        a3Ids = [obj.creaseRef(i,5), obj.creaseRef(i,6)];
        barArea(a3Ids) = a3;
        barEA(a3Ids) = EA3;

        % Distribute target zero strain among the three horizontal spring lines
        sprZeroStrain(obj.creaseRef(i,1)) = (theta0 - pi) * (1 - obj.zeroStrianDistributionFactor) / 2 + pi;
        sprZeroStrain(obj.creaseRef(i,2)) = (theta0 - pi) * (1 - obj.zeroStrianDistributionFactor) / 2 + pi;
        sprZeroStrain(obj.creaseRef(i,5)) = (theta0 - pi) * obj.zeroStrianDistributionFactor + pi;
        sprZeroStrain(obj.creaseRef(i,6)) = (theta0 - pi) * obj.zeroStrianDistributionFactor + pi;
    end
end

%% ---------------------------------------------------------------------
function [barArea, barEA, sprK] = assignCompositePanelProperties(obj, oldPanelNum, barArea, barEA, sprK)
    
	% panel laminate stiffness
    A = obj.LaminateA;

    % --- 连续复材 panel 的等效膜刚度（uniform dilation）
    APanelEff = A(1,1) + 2 * A(1,2) + A(2,2);

    % Panel diagonal-hinge stiffness is calculated by the same helper
    % used for the compliant crease diagonal springs.

    % crease 参数调用
    
	panelSideNodeCount = 1;
    for i = 1:oldPanelNum
        panelNodeNum = numel(obj.panel0{i});
        
        % panelThickness = obj.panelThickVec(i);

        lengthSum = 0;
        panelArea = 0;
        for j = 1:panelNodeNum
            barNum1 = searchBarNumber(obj.barConnect, obj.centerNodeStart + i, panelSideNodeCount);
            node1 = obj.newNode(obj.centerNodeStart + i, :);
            node2 = obj.newNode(panelSideNodeCount, :);

            if j == panelNodeNum
                nextNode = panelSideNodeCount + 1 - panelNodeNum;
            else
                nextNode = panelSideNodeCount + 1;
            end

            barNum2 = searchBarNumber(obj.barConnect, panelSideNodeCount, nextNode);
            node3 = obj.newNode(nextNode, :);

            lengthSum = lengthSum + obj.barLength(barNum1) + obj.barLength(barNum2);
            panelArea = panelArea + 0.5 * norm(cross(node1 - node2, node3 - node2));
            panelSideNodeCount = panelSideNodeCount + 1;
        end
		
		% 复材
		% -----------------------------------------------------------------
        % 1) panel 等效 barEA：由连续体膜能量与 N5B8 bar 网络能量匹配得到
        %    (EA)_panel^eq = S_panel * APanelEff / sum(L_i)
        % -----------------------------------------------------------------
		EApanel = panelArea * APanelEff / lengthSum;
		aPanel = equivalentAreaFromEA(EApanel, obj.panelE);
		
		% -----------------------------------------------------------------
        % 2) panel 等效 spring stiffness：
        %    K_spr,panel = D_x,panel^eff / W_panel
        % -----------------------------------------------------------------
        if obj.naturalTRACTorsionOpen
            kSprPanel = 0; % replaced by unified relaxed-twist calibration
        else
            kSprPanel = calculateCompositePanelDiagonalLineStiffness(obj);
        end

		% -----------------------------------------------------------------
        % 3) panel 等效 spring stiffness：
        %    实验测算的结果
        % -----------------------------------------------------------------

        for j = 1:panelNodeNum
            edgeBarId = panelSideNodeCount - panelNodeNum + j - 1;
            diagBarId = panelSideNodeCount + obj.panelInnerBarStart - panelNodeNum + j - 1;

            barArea(edgeBarId) = barArea(edgeBarId) + aPanel;
            barArea(diagBarId) = barArea(diagBarId) + aPanel;
            barEA(edgeBarId) = barEA(edgeBarId) + EApanel;
            barEA(diagBarId) = barEA(diagBarId) + EApanel;
            sprK(diagBarId) = kSprPanel * obj.barLength(diagBarId);
        end
    end
end

%% ---------------------------------------------------------------------
function kSprPanel = calculateCompositePanelDiagonalLineStiffness(obj)
% Existing composite-panel formula, shared by panel and compliant crease.
% kSprPanel [N] is the stiffness PER UNIT HINGE LENGTH.  Individual
% rotational spring stiffnesses are sprK(e) = kSprPanel * barLength(e)
% and therefore have units [N*m].
    D = obj.LaminateD;

    DxPanelEff = D(1,1) - D(1,2)^2 / D(2,2);
    ratio = (obj.panelThickVec(1) / obj.creaseThickVec(1))^3;
    kSprPanel = 0.1050;
%     kSprPanel = ratio * DxPanelEff / obj.panelW;
end

%% ---------------------------------------------------------------------
function [barArea,barEA,sprK] = assignNaturalTRACCompositeProperties( ...
    obj,oldPanelNum,barArea,barEA,sprK)
% TRAC boom的轴向拉伸刚度,纵向弯曲刚度和轴向扭转刚度转化为N5B8
%   (1) composite membrane EA for the N5B8 bar network;
%   (2) independently match prescribed uniform longitudinal bending energy
%       Bn*L and the FREE-RELAXED small-twist rigidity GJ_n to Abaqus/CLT.
% The only available out-of-plane DOFs are the existing dihedral hinges.
% Therefore panel radial hinges are given a common kPanel [N], and the
% ordinary transverse panel-interface hinges a common kShared [N].
% NO empirical eta = 4 and NO explicit cross-section transition function.
%
% Important limitation: this matches two GENERALIZED 1D modes, not the
% entire anisotropic plate bending constitutive matrix for any 3D shape.
    
% 层合板面内刚度
    A = obj.LaminateA;
    APanelEff = A(1,1)+2*A(1,2)+A(2,2);
    % 计算N5B8杆的面积和杆长
    for ip=1:oldPanelNum
        % 原始面板的四个角点
        C=obj.panel0{ip}; 
        n=numel(C);
        % N5B8插入的中心点
        cnode=obj.centerNodeStart+ip;
        ids=zeros(2*n,1);
        % Panel面板面积
        S=0;
        for j=1:n
            nodej=C(j); 
            next=C(mod(j,n)+1);
            ids(2*j-1)=searchBarNumber(obj.barConnect,cnode,nodej);
            ids(2*j)=searchBarNumber(obj.barConnect,nodej,next);
            if any(ids(2*j-1:2*j)==0)
                error('Missing panel bar in natural N5B8 mesh, panel %d.',ip);
            end
            p1=obj.newNode(cnode,:);
            p2=obj.newNode(nodej,:);
            p3=obj.newNode(next,:);
            S=S+norm(cross(p2-p1,p3-p1))/2;
        end
        % Count each geometric edge in this panel once; shared edges
        % legitimately accumulate contributions from their two panels.
        ids=unique(ids);
        lengthSum=sum(obj.barLength(ids));
        if ~(S>0 && lengthSum>0)
            error('Degenerate natural panel %d.',ip);
        end
        % 连续体应变能得到杆件EA
        EApanel=S*APanelEff/lengthSum;
        barEA(ids)=barEA(ids)+EApanel;
        barArea(ids)=barArea(ids)+equivalentAreaFromEA(EApanel,obj.panelE);
    end
    
    % 确定扭转刚度
    % 识别绞线:所有有效转动绞线
    hingeIds=find(obj.sprIJKL(:,1)>0);
    % 内部绞线
    panelIds=hingeIds(obj.barType(hingeIds)==5);
    % 公共边绞线
    sharedIds=hingeIds(hingeIds<=obj.oldCreaseNum);
    sharedIds=sharedIds(obj.oldCreaseType(sharedIds)>1);
    
    % 构造纵向弯曲和轴向扭转测试位移场
    a=obj.naturalTRACAxis(:)'; 
    t=obj.naturalTRACTransverse(:)';
    a=a/norm(a); 
    t=t-dot(t,a)*a;
    t=t/norm(t); 
    n=cross(a,t); 
    n=n/norm(n);
    P=obj.newNode;
    xa=P*a'; 
    ya=P*t'; 
    zn=P*n';
    L=max(xa)-min(xa);
    % 默认x为轴向坐标
    x=xa-min(xa); 
    % 默认y为横向坐标
    y=ya-mean([min(ya) max(ya)]);
    % A unit curvature (1/m) has out-of-plane displacement 0.5*x^2.
    % A unit twist rate (1/m) has displacement x*y.
    bendMode=0.5*x.^2;
    twistMode=x.*y;
    bendSens=zeros(numel(obj.barLength),1);
    twistSens=zeros(numel(obj.barLength),1);
    epsK=1e-4/max(L,1e-6);
    
    % 
    for jj=1:numel(hingeIds)
        h=hingeIds(jj); 
        nodes=obj.sprIJKL(h,:);
        % 纵向弯曲引起的绞线转角变化
        bendSens(h)=hingeModeDerivative(P,nodes,n,bendMode,epsK);
        % 轴向扭转引起的绞线转角变化
        twistSens(h)=hingeModeDerivative(P,nodes,n,twistMode,epsK);
    end
    % For each unit (1/m) curvature/twist rate the elastic energy is
    % 1/2*kLine*sum_h l_h*(dtheta_h/dkappa)^2.
    % 根据两种变形模式计算弹簧能量：4个能量系数
    bP=sum(obj.barLength(panelIds).*bendSens(panelIds).^2);
    bS=sum(obj.barLength(sharedIds).*bendSens(sharedIds).^2);
    tP=sum(obj.barLength(panelIds).*twistSens(panelIds).^2);
    tS=sum(obj.barLength(sharedIds).*twistSens(sharedIds).^2);
    if ~(bS > 0 && bP > 0 && tP > 0)
        error('Natural N5B8 bending/torsion modal coefficients are degenerate.');
    end
    targetGJ = validateTargetTRACTorsion(obj);
    % One common small-torque relaxation calculation in BOTH mesh modes.
    % No-crease has two hinge families: panel radial (torsion, kPanel)
    % and natural panel interface (bending, kShared). The latter must
    % satisfy the existing prescribed longitudinal bending energy Bn*L.
    % The upper kPanel bound enforces kShared >= 0.
    torsionIds = panelIds(:);
    sharedIds = sharedIds(:);
    baseSprK = zeros(size(sprK));
    basis = makeUnifiedTorsionBasis(obj,baseSprK,torsionIds,sharedIds);
    modal = [tP,tS;bP,bS];
    initialCoefficients = modal\[targetGJ*L;obj.naturalTRACBn*L];
    kMin = max(1e-10,1e-3*abs(initialCoefficients(1)));
    kMax = (obj.naturalTRACBn*L/bP)*0.95;
    if kMin >= kMax
        error('No positive bending-preserving torsion interval in natural N5B8 mesh.');
    end
    evaluate = @(kt) evaluateUnifiedTorsion( ...
        basis,kt,(obj.naturalTRACBn*L-kt*bP)/bS);
    [kPanel,GjFinal] = solveUnifiedTRACCoefficient( ...
        evaluate,targetGJ,kMin,kMax,'natural N5B8');
    kShared = (obj.naturalTRACBn*L-kPanel*bP)/bS;
    sprK(panelIds) = kPanel*obj.barLength(panelIds);
    sprK(sharedIds) = kShared*obj.barLength(sharedIds);

    obj.naturalTRACTorsionDiagnostics = struct( ...
        'mesh','natural-N5B8','GJ_target',targetGJ, ...
        'GJ_relaxed',GjFinal,'Bn_target',obj.naturalTRACBn, ...
        'Bn_prescribed',(kPanel*bP+kShared*bS)/L, ...
        'kPanel_N',kPanel,'kShared_N',kShared, ...
        'panelSpringIds',panelIds,'sharedSpringIds',sharedIds, ...
        'axisLength_m',L,'tP',tP,'tS',tS);
    fprintf(['Natural TRAC N5B8: GJ target=%.9g, relaxed=%.9g N*m^2; ', ...
             'panel kT=%.9g N, shared bending k=%.9g N.\n'], ...
             targetGJ,GjFinal,kPanel,kShared);

end

function d=hingeModeDerivative(P,nodes,n,mode,epsK)
    Pplus=P; Pminus=P;
    Pplus=Pplus+epsK*(mode*n);
    Pminus=Pminus-epsK*(mode*n);
    thp=signedDihedral(Pplus,nodes);
    thm=signedDihedral(Pminus,nodes);
    d=atan2(sin(thp-thm),cos(thp-thm))/(2*epsK);
end

function th=signedDihedral(P,h)
    i=h(1);j=h(2);k=h(3);l=h(4);
    rij=P(i,:)-P(j,:);
    rkj=P(k,:)-P(j,:);
    rkl=P(k,:)-P(l,:);
    m=cross(rij,rkj); nn=cross(rkj,rkl);
    e=rkj/norm(rkj);
    th=atan2(dot(e,cross(m,nn)),dot(m,nn));
end

function sprK = assignUnifiedCompliantTRACTorsion(obj,sprK)
% Calibrate on the ACTUAL split mesh, rather than searching for original
% panel bars (which no longer exist after compliant crease splitting).
% ONE kT [N] is assigned to both N5B8 panel radial hinges and the four
% diagonal hinges of each N7B12 crease. Existing folding-spring and other
% base contributions are left intact.
    targetGJ = validateTargetTRACTorsion(obj);
    valid = obj.sprIJKL(:,1)>0;
    allIds = find(valid);
    panelIds = allIds(obj.barType(allIds)==5);
    diagonalIds = zeros(0,1);
    foldingIds = zeros(0,1);
    for ic = 1:obj.oldCreaseNum
        if obj.oldCreaseType(ic)<=1
            continue;
        end
        diagonalIds = [diagonalIds; obj.creaseRef(ic,[3 4 7 8])']; %#ok<AGROW>
        foldingIds = [foldingIds; obj.creaseRef(ic,[1 2 5 6])']; %#ok<AGROW>
    end
    torsionIds = unique([panelIds(:);diagonalIds(:)]);
    diagonalIds = unique(diagonalIds);
    foldingIds = unique(foldingIds);

    baseSprK = sprK;
    baseSprK(torsionIds) = 0;
    basis = makeUnifiedTorsionBasis(obj,baseSprK,torsionIds,zeros(0,1));
    % Positive kT increases the positive-semidefinite torsional Hessian.
    % The OTHER spring families, including crease folding springs,
    % remain fixed. If their baseline already exceeds the physical GJ,
    % there is no nonnegative kT solution and this is reported explicitly.
    % Purely numerical upper bracket; it does not depend on D_x/panelW.
    kMax = max(0.05,targetGJ/max(basis.L^2,1e-12));
    % Avoid a numerically singular near-zero diagonal-stiffness matrix.
    kMin = max(1e-7,kMax*1e-4);
    evaluate = @(kt) evaluateUnifiedTorsion(basis,kt,0);
    [kT,GjFinal] = solveUnifiedTRACCoefficient( ...
        evaluate,targetGJ,kMin,kMax,'compliant N5B8+N7B12',true);
%     kT_New = 0.1050;
    sprK(torsionIds) = kT*obj.barLength(torsionIds);
%     sprK(torsionIds) = kT_New*obj.barLength(torsionIds);

    % This identity is in terms of per-unit-hinge-length coefficients [N].
    % Both the natural panel diagonals and localized crease diagonals use
    % the SAME kT. Their actual sprK entries still scale by hinge length.
    obj.naturalTRACTorsionDiagnostics = struct( ...
        'mesh','compliant-N5B8-N7B12','GJ_target',targetGJ, ...
        'GJ_relaxed',GjFinal,'kPanel_N',kT,'kCreaseDiagonal_N',kT, ...
        'panelSpringIds',panelIds,'creaseDiagonalSpringIds',diagonalIds, ...
        'foldingSpringIds',foldingIds,'axisLength_m',basis.L, ...
        'calibration','free-relaxed global small-torque with identical panel/crease kT');
    fprintf(['Compliant TRAC: GJ target=%.9g, relaxed=%.9g N*m^2; ', ...
             'panel and crease diagonal kT=%.9g N; folding unchanged.\n'], ...
             targetGJ,GjFinal,kT);
end

function targetGJ = validateTargetTRACTorsion(obj)
    targetGJ = obj.naturalTRACGJ;
    if ~isscalar(targetGJ) || ~isnumeric(targetGJ) || ...
            ~isfinite(targetGJ) || targetGJ<=0
        error('naturalTRACGJ must be a positive scalar [N*m^2].');
    end
end

function basis = makeUnifiedTorsionBasis(obj,baseSprK,torsionIds,sharedIds)
% All hinge energies share the SAME geometric linearization, pure torque
% load, and free-interior/static-relaxation boundary conditions.
    P = obj.newNode;
    N = size(P,1);
    a = obj.naturalTRACAxis(:);
    t = obj.naturalTRACTransverse(:);
    if numel(a)~=3 || numel(t)~=3
        error('naturalTRACAxis/transverse must each have three components.');
    end
    a=a/norm(a);
    t=t-(a'*t)*a;
    if norm(t)<1e-12
        error('TRAC axis and transverse directions are collinear.');
    end
    t=t/norm(t);
    n=cross(a,t); n=n/norm(n);
    axial=P*a; transverse=P*t;
    L=max(axial)-min(axial);
    if ~(L>0)
        error('TRAC span must be positive.');
    end
    tol=1e-8*L;
    left=find(abs(axial-min(axial))<tol);
    right=find(abs(axial-max(axial))<tol);
    if numel(left)<2 || numel(right)<2
        error('Each TRAC end must have at least two distinct transverse nodes.');
    end
    leverR=transverse(right)-mean(transverse(right));
    if sum(leverR.^2)<=eps
        error('Right TRAC end has zero transverse lever arm.');
    end
    f=zeros(N,1);
    f(right)=leverR/sum(leverR.^2); % Net force 0; torque 1 N*m.
    free=setdiff((1:N)',left);
    g=axial(free)-min(axial);
    if norm(g)<1e-15
        error('Cannot define the out-of-plane rigid-body gauge.');
    end
    g=g/norm(g);

    torsionIds=unique(torsionIds(:));
    sharedIds=unique(sharedIds(:));
    if any(ismember(torsionIds,sharedIds))
        error('Torsion and shared bending hinge families overlap.');
    end
    if numel(baseSprK)~=numel(obj.barLength)
        error('Stiffness vector size differs from barLength.');
    end
    valid=find(obj.sprIJKL(:,1)>0);
    if any(~ismember(torsionIds,valid)) || any(~ismember(sharedIds,valid))
        error('One or more target hinges have invalid IJKL connectivity.');
    end
    Kbase=zeros(N,N); Ktor=zeros(N,N); Kshared=zeros(N,N);
    hstep=max(1e-10,1e-7*L);
    for ii=1:numel(valid)
        e=valid(ii); nodes=obj.sprIJKL(e,:);
        grad=zeros(N,1);
        for k=1:4
            nd=nodes(k);
            Pp=P; Pm=P;
            Pp(nd,:)=Pp(nd,:)+hstep*n';
            Pm(nd,:)=Pm(nd,:)-hstep*n';
            tp=signedDihedral(Pp,nodes);
            tm=signedDihedral(Pm,nodes);
            grad(nd)=grad(nd)+atan2(sin(tp-tm),cos(tp-tm))/(2*hstep);
        end
        Kg=grad*grad';
        if any(e==torsionIds)
            Ktor=Ktor+obj.barLength(e)*Kg;
        elseif any(e==sharedIds)
            Kshared=Kshared+obj.barLength(e)*Kg;
        elseif baseSprK(e)~=0
            Kbase=Kbase+baseSprK(e)*Kg;
        end
    end
    basis.Kbase=Kbase(free,free);
    basis.Ktor=Ktor(free,free);
    basis.Kshared=Kshared(free,free);
    basis.f=f(free);
    basis.g=g;
    basis.free=free;
    basis.right=right;
    basis.left=left;
    basis.transverse=transverse;
    basis.L=L;
    basis.N=N;
end

function Gj = evaluateUnifiedTorsion(basis,kT,kShared)
    Kff=basis.Kbase+kT*basis.Ktor+kShared*basis.Kshared;
    % The cantilever has a remaining out-of-plane rigid rotation about
    % transverse t. Eliminate only this mode (the loading is orthogonal
    % to it); it is NOT extra material stiffness.
    gaugeScale=max(abs(trace(Kff))/numel(basis.free),1);
    Kreg=Kff+gaugeScale*(basis.g*basis.g');

    z=zeros(basis.N,1);
    z(basis.free)=Kreg\basis.f;
    trans=basis.transverse;
    p1=trans(basis.right)-mean(trans(basis.right));
    p0=trans(basis.left)-mean(trans(basis.left));
    phiR=sum(p1.*z(basis.right))/sum(p1.^2);
    phiL=sum(p0.*z(basis.left))/sum(p0.^2);
    phi=phiR-phiL;
    if ~(isfinite(phi) && phi>0)
        Gj=NaN;
    else
        Gj=basis.L/phi; % Unit applied axial torque.
    end
end

function [kT,Gj] = solveUnifiedTRACCoefficient(evaluate,target,lo,hi,tag,expandHi)
% Bisection with an explicit feasibility check: never fake a fit by
% assigning negative stiffness or silently keeping the bending-based k.
    if nargin<6; expandHi=false; end
    Glo=evaluate(lo);
    Ghi=evaluate(hi);
    if expandHi
        for it=1:24
            if isfinite(Ghi) && Ghi>=target; break; end
            hi=hi*2;
            Ghi=evaluate(hi);
        end
    end
    increasing = Ghi>=Glo;
    for it=1:75
        mid=(lo+hi)/2;
        Gmid=evaluate(mid);
        if ~isfinite(Gmid)
            error('%s: singular system at kT=%.9g.',tag,mid);
        end
        if abs(Gmid-target)/target<1e-7
            break;
        end
        if (Gmid<target)==increasing
            lo=mid;
        else
            hi=mid;
        end
    end
    kT=mid; Gj=Gmid;
end

%% ---------------------------------------------------------------------
function [barArea, barEA, sprK, sprZeroStrain] = assignConcentratedHingeProperties( ...
    obj, oldPanelNum, barArea, barEA, sprK, sprZeroStrain)

    for i = 1:obj.oldCreaseNum
        if obj.oldCreaseType(i) <= 1
            continue;
        end

        creaseWidth = obj.creaseWidthVec(i);
        creaseThickness = obj.creaseThickVec(i);
        creaseLength = obj.barLength(i);
        theta0 = obj.currentRotZeroStrain(i);

        kHinge = calculateKhingeLegacy(creaseWidth, creaseThickness, obj.creaseE);
        sprK(i) = creaseLength * kHinge;
        sprZeroStrain(i) = theta0;
    end

    for i = 1:oldPanelNum
        panelNodeNum = numel(obj.panel0{i});
        panelThickness = obj.panelThickVec(i);
        panelNodes = obj.panel0{i};

        lengthSum = 0;
        panelArea = 0;
        for j = 1:panelNodeNum
            barNum1 = searchBarNumber(obj.barConnect, obj.centerNodeStart + i, panelNodes(j));
            node1 = obj.newNode(obj.centerNodeStart + i, :);
            node2 = obj.newNode(panelNodes(j), :);

            if j == panelNodeNum
                barNum2 = searchBarNumber(obj.barConnect, panelNodes(1), panelNodes(j));
                node3 = obj.newNode(panelNodes(1), :);
            else
                barNum2 = searchBarNumber(obj.barConnect, panelNodes(j), panelNodes(j + 1));
                node3 = obj.newNode(panelNodes(j + 1), :);
            end

            lengthSum = lengthSum + obj.barLength(barNum1) + obj.barLength(barNum2);
            panelArea = panelArea + 0.5 * norm(cross(node1 - node2, node3 - node2));
        end

        aPanel = calculateApanelLegacy(panelThickness, panelArea, obj.panelPoisson, lengthSum);
        EApanel = obj.panelE * aPanel;
        kSprPanel = calculateKsprPanelLegacy(obj.panelW, panelThickness, obj.panelE);

        for j = 1:panelNodeNum
            barNum1 = searchBarNumber(obj.barConnect, obj.centerNodeStart + i, panelNodes(j));
            if j == panelNodeNum
                barNum2 = searchBarNumber(obj.barConnect, panelNodes(1), panelNodes(j));
            else
                barNum2 = searchBarNumber(obj.barConnect, panelNodes(j), panelNodes(j + 1));
            end

            barArea(barNum1) = barArea(barNum1) + aPanel;
            barArea(barNum2) = barArea(barNum2) + aPanel;
            barEA(barNum1) = barEA(barNum1) + EApanel;
            barEA(barNum2) = barEA(barNum2) + EApanel;
            sprK(barNum1) = kSprPanel * obj.barLength(barNum1);
        end
    end
end

%% ---------------------------------------------------------------------
function EA1 = calculateEA1Equivalent(creaseLength, Ax)
    % Accepted equivalent-stiffness mapping:
    %   A1(eq) = Ax * L / (2 * E_ref)
    % therefore EA1 = E_ref * A1(eq) = Ax * L / 2.
    EA1 = Ax * creaseLength / 2;
end

function EA2 = calculateEA2Equivalent(creaseLength, creaseWidth, A66)
    % From the original shear-matching formula, E*t/(2*(1+nu)) is replaced
    % by the laminate in-plane shear stiffness A66.
    EA2 = ((creaseLength^2 + creaseWidth^2)^(1.5) / (2 * creaseLength * creaseWidth)) * A66;
end

function kSpr1 = calculateKspr1Equivalent(Dx, creaseWidth, creaseLength)
    % 实验测算的结果
    % 此处的2源自于实验中只使用了0.5*creaseWidth,进行公式推导时，自然引入了2
    Bf = 0.0394;
    kSpr1 = 2 * 3 * Bf / (creaseWidth*creaseLength);
end

%% Legacy isotropic formulas -------------------------------------------------
function a1 = calculateA1Legacy(creaseLength, creaseThickness, creasePoisson)
    a1 = creaseLength * creaseThickness / (2 * (1 - creasePoisson^2));
end

function a2 = calculateA2Legacy(creaseLength, creaseWidth, creaseThickness, creasePoisson)
    a2 = ((creaseLength^2 + creaseWidth^2)^1.5) / (4 * (1 + creasePoisson)) * creaseThickness / (creaseLength * creaseWidth);
end

function kSpr1 = calculateKspr1Legacy(creaseE, creaseThickness, creaseWidth)
    kSpr1 = creaseE * creaseThickness^3 / (4 * creaseWidth);
end

function kSpr2 = calculateKspr2Legacy(creaseE, creaseThickness, creaseWidth, diagonalRate)
    kSpr2 = diagonalRate * creaseE * creaseThickness^3 / (4 * creaseWidth);
end

function aPanel = calculateApanelLegacy(panelThickness, panelArea, panelPoisson, lengthSum)
    aPanel = 2 * panelThickness * panelArea / ((1 - panelPoisson) * lengthSum);
end

function kSprPanel = calculateKsprPanelLegacy(panelWidth, panelThickness, panelE)
    kSprPanel = panelE * panelThickness^3 / (12 * panelWidth);
end

function kHinge = calculateKhingeLegacy(creaseWidth, creaseThickness, creaseE)
    kHinge = creaseE * creaseThickness^3 / (12 * creaseWidth);
end

%% Utilities -----------------------------------------------------------------
function area = equivalentAreaFromEA(EA, modulusReference)
    if isempty(modulusReference) || modulusReference <= 0
        area = 0;
    else
        area = EA / modulusReference;
    end
end

function barNumber = searchBarNumber(newBarConnect, i, j)
    minIndex = min(i, j);
    maxIndex = max(i, j);
    barNumber = 0;

    for k = 1:size(newBarConnect, 1)
        if min(newBarConnect(k,1), newBarConnect(k,2)) == minIndex && ...
           max(newBarConnect(k,1), newBarConnect(k,2)) == maxIndex
            barNumber = k;
            return;
        end
    end
end
