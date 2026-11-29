%% Compute equivalent axial force resultant and tangent rigidity of bars
%
% In the equivalent-stiffness formulation, each bar is assigned a direct
% axial rigidity (EA). The constitutive law is therefore
%   N = (EA)_eq * E
% where E is the one-dimensional Green-Lagrange strain, N is the axial
% force resultant per unit reference length, and (EA)_eq is stored in
% obj.barAxialRigidity.

function [Nbar, Cbar] = Bar_Cons(obj, Ex)
    Nbar = obj.barAxialRigidity .* Ex;
    Cbar = obj.barAxialRigidity;
end
