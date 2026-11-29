%% Strain Ex
% The fuction calculate the strains of bars when given the deformation
%
% Input: 
%       U               : current deformation field;
%       barArea         : area of bars;
%       barLength       : length of bars;
%       barConnect      : the two nodal number of bars;
%       newNode         : nodal coordinates of meshed origami;
% Output: 
%       Ex              : the strain vector of the bar elements;
%

function [Ex]=Bar_Strain (obj,U,newNode,barArea,barConnect,barLength)

    Ex=zeros(size(barArea));
    A=size(barArea);
    N=A(1);
    
    %% Vectorized Version
    NodeIndex1=barConnect(:,1);
    NodeIndex2=barConnect(:,2);
    
    node1=newNode(NodeIndex1,:);
    node2=newNode(NodeIndex2,:);
    
    B1n=(1./(barLength.*barLength)).*[-(node2-node1) (node2-node1)];  
    
    iden=eye(3);
    idenMat=[iden -iden; -iden iden];
    
    Utemp=[U(NodeIndex1,:)';U(NodeIndex2,:)'];     
    B2Utemp=(1./(barLength.*barLength)).*(idenMat*Utemp)';  
    Ex=dot(B1n,Utemp',2)+0.5*dot(B2Utemp,Utemp',2);
    
end