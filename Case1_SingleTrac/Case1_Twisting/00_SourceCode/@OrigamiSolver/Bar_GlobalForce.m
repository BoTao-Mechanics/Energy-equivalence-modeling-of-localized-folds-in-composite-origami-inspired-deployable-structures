%% Assemble internal force vector of bars using equivalent axial rigidity
%
% Input:
%   U         : current displacement field
%   Nbar      : equivalent axial force resultant, Nbar = (EA)_eq * E
%   Cbar      : equivalent tangent rigidity, Cbar = (EA)_eq
%   barLength : reference length of each bar
%   barConnect: nodal connectivity of bars
%   newNode   : nodal coordinates of the meshed origami
%
% Output:
%   Tbar      : assembled internal force vector from bar elements

function [Tbar] = Bar_GlobalForce(obj, U, Nbar, Cbar, barLength, barConnect, newNode)
    nodeCount = size(newNode, 1);
    Tbar = zeros(3 * nodeCount, 1);

    nodeIndex1 = barConnect(:, 1);
    nodeIndex2 = barConnect(:, 2);
    node1 = newNode(nodeIndex1, :);
    node2 = newNode(nodeIndex2, :);

    invLengthSq = 1 ./ (barLength .* barLength);
    B1n = invLengthSq .* [-(node2 - node1), (node2 - node1)];

    I3 = eye(3);
    B2Pattern = [I3, -I3; -I3, I3];
    Utemp = [U(nodeIndex1, :)'; U(nodeIndex2, :)'];
    B2Utemp = invLengthSq .* (B2Pattern * Utemp)';

    % Element force contribution: Nbar * L0 * dE/du 
    % Nbar = Sx * Ae = (E*Ae)*Ex
    Ttemp = (Nbar .* barLength) .* (B1n + B2Utemp);

    dofIndex1 = 3 * nodeIndex1 - 2;
    dofIndex2 = 3 * nodeIndex2 - 2;
    scatterIndex = [dofIndex1, dofIndex1 + 1, dofIndex1 + 2, ...
                    dofIndex2, dofIndex2 + 1, dofIndex2 + 2];

    scatterIndex = scatterIndex(:);
    Ttemp = Ttemp(:);

    for k = 1:numel(scatterIndex)
        Tbar(scatterIndex(k)) = Tbar(scatterIndex(k)) + Ttemp(k);
    end
end
