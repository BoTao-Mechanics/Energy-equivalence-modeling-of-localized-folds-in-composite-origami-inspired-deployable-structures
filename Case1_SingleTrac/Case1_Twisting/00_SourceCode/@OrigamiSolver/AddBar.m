%% ========================================================================
% 文件: AddBar.m
% 功能: 向求解器中添加一个 bar 单元，并登记其连接关系、长度与刚度相关参数。
% 函数: AddBar
% 输入:
%   obj - OrigamiSolver 对象，包含模型、网格与求解状态。
%   n1 - 第 1 个节点编号。
%   n2 - 第 2 个节点编号。
%   BarArea - bar 单元面积或等效面积。
%   L - 长度参数；具体含义见函数内部。

function AddBar(obj,n1,n2,BarArea,L)

    currentBarNum=size(obj.barType);
    currentBarNum=max(currentBarNum);

    obj.barType(currentBarNum+1,:)=1;
    obj.barConnect(currentBarNum+1,:)=[n1,n2];
    obj.barArea(currentBarNum+1,:)=BarArea;
    obj.barLength(currentBarNum+1,:)=L;

    obj.sprK(currentBarNum+1,:)=0;
    obj.sprIJKL(currentBarNum+1,:)=[0,0,0,0];
    obj.currentSprZeroStrain(currentBarNum+1,:)=0;


end