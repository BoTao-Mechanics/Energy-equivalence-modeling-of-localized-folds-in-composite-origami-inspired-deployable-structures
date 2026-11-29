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
        [barArea, barEA, sprK, sprZeroStrain] = assignCompliantCreaseProperties( ...
            obj, barArea, barEA, sprK, sprZeroStrain);
        
        % 复合材料 panel
        [barArea, barEA, sprK] = assignCompositePanelProperties( ...
                obj, oldPanelNum, barArea, barEA, sprK);
            
%         % 均质材料 panel
%         [barArea, barEA, sprK] = assignPanelProperties( ...
%         obj, oldPanelNum, barArea, barEA, sprK);

    else
        [barArea, barEA, sprK, sprZeroStrain] = assignConcentratedHingeProperties( ...
            obj, oldPanelNum, barArea, barEA, sprK, sprZeroStrain);
    end

    % Homogeneous carbon connector bars are appended after the origami
    % bar-and-hinge bars. They only contribute axial stiffness and carry no
    % rotational spring.
    [barArea, barEA, sprK, sprZeroStrain] = assignCarbonBarProperties( ...
        obj, barArea, barEA, sprK, sprZeroStrain);

    obj.barArea = barArea;
    obj.barAxialRigidity = barEA;
    obj.sprK = sprK;
    obj.currentSprZeroStrain = sprZeroStrain;
end

%% ---------------------------------------------------------------------
function [barArea, barEA, sprK, sprZeroStrain] = assignCarbonBarProperties( ...
    obj, barArea, barEA, sprK, sprZeroStrain)

    if isempty(obj.barType)
        return;
    end

    carbonIds = find(obj.barType == obj.carbonBarType);
    if isempty(carbonIds)
        return;
    end

    nCarbon = numel(carbonIds);

    if ~isempty(obj.carbonBarEA)
        EA = expandProperty(obj.carbonBarEA, nCarbon, 'carbonBarEA');
    elseif ~isempty(obj.carbonBarE) && ~isempty(obj.carbonBarArea) && obj.carbonBarE > 0 && all(obj.carbonBarArea(:) > 0)
        EA = obj.carbonBarE * expandProperty(obj.carbonBarArea, nCarbon, 'carbonBarArea');
    else
        error('Carbon bars exist, but carbon axial rigidity is undefined. Set obj.carbonBarEA, or obj.carbonBarE and obj.carbonBarArea.');
    end

    if ~isempty(obj.carbonBarArea) && all(obj.carbonBarArea(:) >= 0)
        area = expandProperty(obj.carbonBarArea, nCarbon, 'carbonBarArea');
    else
        area = zeros(nCarbon,1);
    end

    barEA(carbonIds) = EA;
    barArea(carbonIds) = area;
    sprK(carbonIds) = 0;
    sprZeroStrain(carbonIds) = 0;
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
            kSpr1 = calculateKspr1Equivalent(obj.creaseBendingStiffnessX, creaseWidth);
            kSpr2 = obj.diagonalRate * kSpr1;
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
    D = obj.LaminateD;

    % --- 连续复材 panel 的等效膜刚度（uniform dilation）
    APanelEff = A(1,1) + 2 * A(1,2) + A(2,2);

    % --- 连续复材 panel 的等效弯曲刚度（与 crease 的自由边条带写法一致）
    DxPanelEff = D(1,1) - D(1,2)^2 / D(2,2);
    
    % 刚度缩放比例(panel/crease)
    ratio = obj.panelThickVec(1)^3 / obj.creaseThickVec(1)^3;
	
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
        kSprPanel = ratio * DxPanelEff / obj.panelW;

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
% function [barArea, barEA, sprK] = assignPanelProperties(obj, oldPanelNum, barArea, barEA, sprK)
%     panelSideNodeCount = 1;
% 
%     for i = 1:oldPanelNum
%         panelNodeNum = numel(obj.panel0{i});
%         panelThickness = obj.panelThickVec(i);
% 
%         lengthSum = 0;
%         panelArea = 0;
%         for j = 1:panelNodeNum
%             barNum1 = searchBarNumber(obj.barConnect, obj.centerNodeStart + i, panelSideNodeCount);
%             node1 = obj.newNode(obj.centerNodeStart + i, :);
%             node2 = obj.newNode(panelSideNodeCount, :);
% 
%             if j == panelNodeNum
%                 nextNode = panelSideNodeCount + 1 - panelNodeNum;
%             else
%                 nextNode = panelSideNodeCount + 1;
%             end
% 
%             barNum2 = searchBarNumber(obj.barConnect, panelSideNodeCount, nextNode);
%             node3 = obj.newNode(nextNode, :);
% 
%             lengthSum = lengthSum + obj.barLength(barNum1) + obj.barLength(barNum2);
%             panelArea = panelArea + 0.5 * norm(cross(node1 - node2, node3 - node2));
%             panelSideNodeCount = panelSideNodeCount + 1;
%         end
% 
%         aPanel = calculateApanelLegacy(panelThickness, panelArea, obj.panelPoisson, lengthSum);
%         EApanel = obj.panelE * aPanel;
%         kSprPanel = calculateKsprPanelLegacy(obj.panelW, panelThickness, obj.panelE);
% 
%         for j = 1:panelNodeNum
%             edgeBarId = panelSideNodeCount - panelNodeNum + j - 1;
%             diagBarId = panelSideNodeCount + obj.panelInnerBarStart - panelNodeNum + j - 1;
% 
%             barArea(edgeBarId) = barArea(edgeBarId) + aPanel;
%             barArea(diagBarId) = barArea(diagBarId) + aPanel;
%             barEA(edgeBarId) = barEA(edgeBarId) + EApanel;
%             barEA(diagBarId) = barEA(diagBarId) + EApanel;
%             sprK(diagBarId) = kSprPanel * obj.barLength(diagBarId);
%         end
%     end
% end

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

function kSpr1 = calculateKspr1Equivalent(Dx, creaseWidth)
    % Accepted equivalent-stiffness mapping:
    %   Kspr1 = 3 * D_x / W
    kSpr1 = 3 * Dx / creaseWidth;
end

function vec = expandProperty(value, n, name)
    if isscalar(value)
        vec = value * ones(n,1);
    elseif numel(value) == n
        vec = value(:);
    else
        error('%s must be a scalar or have one value per carbon bar.', name);
    end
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
