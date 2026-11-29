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

function AddBar(obj,n1,n2,BarArea,L,varargin)

    currentBarNum=size(obj.barType);
    currentBarNum=max(currentBarNum);

    % Optional name-value pairs for generic appended bars:
    %   'Type' : barType, default 1
    %   'EA'   : axial rigidity, optional
    barType = 1;
    EA = [];
    if mod(numel(varargin),2) ~= 0
        error('AddBar optional arguments must be name-value pairs.');
    end
    for k = 1:2:numel(varargin)
        switch lower(varargin{k})
            case 'type'
                barType = varargin{k+1};
            case 'ea'
                EA = varargin{k+1};
            otherwise
                error('Unknown AddBar option: %s', varargin{k});
        end
    end

    obj.barType(currentBarNum+1,:)=barType;
    obj.barConnect(currentBarNum+1,:)=[n1,n2];
    obj.barArea(currentBarNum+1,:)=BarArea;
    obj.barLength(currentBarNum+1,:)=L;
    if ~isempty(EA)
        obj.barAxialRigidity(currentBarNum+1,:)=EA;
    end

    obj.sprK(currentBarNum+1,:)=0;
    obj.sprIJKL(currentBarNum+1,:)=[0,0,0,0];
    obj.currentSprZeroStrain(currentBarNum+1,:)=0;


end