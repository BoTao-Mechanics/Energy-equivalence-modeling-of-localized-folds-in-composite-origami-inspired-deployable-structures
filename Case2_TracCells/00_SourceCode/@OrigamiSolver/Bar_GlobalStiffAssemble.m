%% Assemble bar stiffness matrix using equivalent axial rigidity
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
%   Kbar      : assembled tangent stiffness matrix from bar elements

function [Kbar] = Bar_GlobalStiffAssemble(obj, U, Nbar, Cbar, barLength, barConnect, newNode) %#ok<INUSD>
    nodeCount = size(newNode, 1);
    barCount = numel(Cbar);
    Kbar = zeros(3 * nodeCount, 3 * nodeCount);

    nodeIndex1 = barConnect(:, 1);
    nodeIndex2 = barConnect(:, 2);
    node1 = newNode(nodeIndex1, :);
    node2 = newNode(nodeIndex2, :);

    invLengthSq = 1 ./ (barLength .* barLength);
    B1 = invLengthSq .* [-(node2 - node1), (node2 - node1)];

    I3 = eye(3);
    B2Pattern = [I3, -I3; -I3, I3];
    B2 = [invLengthSq .* B2Pattern(1, :), ...
          invLengthSq .* B2Pattern(2, :), ...
          invLengthSq .* B2Pattern(3, :), ...
          invLengthSq .* B2Pattern(4, :), ...
          invLengthSq .* B2Pattern(5, :), ...
          invLengthSq .* B2Pattern(6, :)];

    Utemp = [U(nodeIndex1, :), U(nodeIndex2, :)];
    B2U = [dot(B2(:,  1: 6), Utemp, 2), ...
           dot(B2(:,  7:12), Utemp, 2), ...
           dot(B2(:, 13:18), Utemp, 2), ...
           dot(B2(:, 19:24), Utemp, 2), ...
           dot(B2(:, 25:30), Utemp, 2), ...
           dot(B2(:, 31:36), Utemp, 2)];

    dEdu = B1 + B2U;
    dEduOuter = [dEdu(:,1).*dEdu, ...
                 dEdu(:,2).*dEdu, ...
                 dEdu(:,3).*dEdu, ...
                 dEdu(:,4).*dEdu, ...
                 dEdu(:,5).*dEdu, ...
                 dEdu(:,6).*dEdu];

    Ktemp = (Cbar .* barLength) .* dEduOuter + (Nbar .* barLength) .* B2;

    dofIndex1 = 3 * nodeIndex1 - 2;
    dofIndex2 = 3 * nodeIndex2 - 2;
    elementDofs = [dofIndex1, dofIndex1 + 1, dofIndex1 + 2, ...
                   dofIndex2, dofIndex2 + 1, dofIndex2 + 2];

    index = zeros(barCount, 6, 6, 2);
    index(:,1,:,2) = elementDofs;
    index(:,2,:,2) = elementDofs;
    index(:,3,:,2) = elementDofs;
    index(:,4,:,2) = elementDofs;
    index(:,5,:,2) = elementDofs;
    index(:,6,:,2) = elementDofs;

    index(:,:,1,1) = elementDofs;
    index(:,:,2,1) = elementDofs;
    index(:,:,3,1) = elementDofs;
    index(:,:,4,1) = elementDofs;
    index(:,:,5,1) = elementDofs;
    index(:,:,6,1) = elementDofs;

    index = reshape(index, [barCount * 36, 2]);
    Ktemp = Ktemp(:);

    for k = 1:numel(Ktemp)
        Kbar(index(k,1), index(k,2)) = Kbar(index(k,1), index(k,2)) + Ktemp(k);
    end
end
