%% Add homogeneous carbon bar elements to a meshed TRAC bar-and-hinge model
%
% Carbon bars are appended AFTER the origami bar-and-hinge bars. They use
% barType = obj.carbonBarType (=6 by default), share nodes with the TRAC
% mesh, and have no rotational spring contribution.
%
% Usage examples
% --------------
%   obj.AddCarbonBars([n1 n2; n3 n4], 'EA', EAcarbon);
%   obj.AddCarbonBars([x1 y1 z1 x2 y2 z2; ...], 'EA', EAcarbon, 'Mode','point');
%
% In point mode, each endpoint is snapped to the closest existing newNode.
% This enforces the fixed/common-node connection between carbon rods and
% the TRAC rod mesh. No new node is created in this function.

function AddCarbonBars(obj, carbonBars, varargin)
    opts = parseOptions(varargin{:});

    if isempty(carbonBars)
        return;
    end

    if isempty(obj.barConnect)
        error('AddCarbonBars must be called after Mesh_Mesh, because carbon rods must share existing TRAC mesh nodes.');
    end

    if isempty(opts.EA)
        if isempty(opts.E) || isempty(opts.Area)
            error('Carbon bar axial rigidity is undefined. Provide ''EA'' or both ''E'' and ''Area''.');
        end
        opts.EA = opts.E * opts.Area;
    end

    mode = lower(opts.Mode);
    if strcmp(mode, 'auto')
        if size(carbonBars,2) == 2
            mode = 'node';
        elseif size(carbonBars,2) == 6
            mode = 'point';
        else
            error('carbonBars must be n-by-2 node connectivity or n-by-6 endpoint coordinates.');
        end
    end

    switch mode
        case 'node'
            if size(carbonBars,2) ~= 2
                error('Node mode requires an n-by-2 node-connectivity matrix.');
            end
            carbonConn = round(carbonBars);
        case 'point'
            if size(carbonBars,2) ~= 6
                error('Point mode requires an n-by-6 matrix: [x1 y1 z1 x2 y2 z2].');
            end
            carbonConn = zeros(size(carbonBars,1),2);
            for e = 1:size(carbonBars,1)
                carbonConn(e,1) = findNearestNode(obj.newNode, carbonBars(e,1:3), opts.Tolerance);
                carbonConn(e,2) = findNearestNode(obj.newNode, carbonBars(e,4:6), opts.Tolerance);
            end
        otherwise
            error('Unknown AddCarbonBars mode: %s', opts.Mode);
    end

    if any(carbonConn(:) < 1) || any(carbonConn(:) > size(obj.newNode,1))
        error('Carbon bar connectivity contains invalid node IDs.');
    end
    if any(carbonConn(:,1) == carbonConn(:,2))
        error('A carbon bar has identical end nodes after snapping. Check endpoint coordinates/tolerance.');
    end

    nAdd = size(carbonConn,1);
    oldBarNum = size(obj.barConnect,1);
    newIds = oldBarNum + (1:nAdd);

    obj.barConnect(newIds,:) = carbonConn;
    obj.barType(newIds,1) = obj.carbonBarType;

    % Carbon bars carry no rotational spring.
    ensureRows(obj, newIds(end));
    obj.sprIJKL(newIds,:) = 0;
    obj.newCrease2OldCrease(newIds,1) = 0;
    obj.sprK(newIds,1) = 0;
    obj.currentSprZeroStrain(newIds,1) = 0;

    % Length and mechanical placeholders. Mesh_MechanicalProperty will also
    % assign these values before solving; assigning them here makes plotting
    % and immediate inspection safe.
    for k = 1:nAdd
        id = newIds(k);
        n1 = carbonConn(k,1);
        n2 = carbonConn(k,2);
        obj.barLength(id,1) = norm(obj.newNode(n2,:) - obj.newNode(n1,:));
    end

    eaVec = expandToVector(opts.EA, nAdd, 'EA');
    if isempty(opts.Area)
        areaVec = zeros(nAdd,1);
    else
        areaVec = expandToVector(opts.Area, nAdd, 'Area');
    end

    obj.barAxialRigidity(newIds,1) = eaVec;
    obj.barArea(newIds,1) = areaVec;
    obj.carbonBarIndex = newIds(:);
    obj.carbonBarConnect = carbonConn;
    obj.carbonBarEA = eaVec;
    if ~isempty(opts.Area)
        obj.carbonBarArea = areaVec;
    end
end

%% ---------------------------------------------------------------------
function opts = parseOptions(varargin)
    opts.Mode = 'auto';
    opts.Tolerance = 1.0e-6;
    opts.EA = [];
    opts.E = [];
    opts.Area = [];

    if mod(numel(varargin),2) ~= 0
        error('Optional arguments must be name-value pairs.');
    end

    for i = 1:2:numel(varargin)
        key = lower(varargin{i});
        val = varargin{i+1};
        switch key
            case 'mode'
                opts.Mode = val;
            case 'tolerance'
                opts.Tolerance = val;
            case 'ea'
                opts.EA = val;
            case 'e'
                opts.E = val;
            case 'area'
                opts.Area = val;
            otherwise
                error('Unknown AddCarbonBars option: %s', varargin{i});
        end
    end
end

function nodeId = findNearestNode(newNode, point, tol)
    dist = sqrt(sum((newNode - point).^2, 2));
    [minDist, nodeId] = min(dist);
    if minDist > tol
        error(['No existing TRAC mesh node found within tolerance. ', ...
               'Closest distance = %.6g, tolerance = %.6g. ', ...
               'Use a larger tolerance only if nearest-node snapping is intended.'], minDist, tol);
    end
end

function vec = expandToVector(value, n, name)
    if isscalar(value)
        vec = value * ones(n,1);
    elseif numel(value) == n
        vec = value(:);
    else
        error('%s must be a scalar or have one value per carbon bar.', name);
    end
end

function ensureRows(obj, nRows)
    if size(obj.sprIJKL,1) < nRows
        obj.sprIJKL(nRows,4) = 0;
    end
    if size(obj.newCrease2OldCrease,1) < nRows
        obj.newCrease2OldCrease(nRows,1) = 0;
    end
    if size(obj.sprK,1) < nRows
        obj.sprK(nRows,1) = 0;
    end
    if size(obj.currentSprZeroStrain,1) < nRows
        obj.currentSprZeroStrain(nRows,1) = 0;
    end
    if size(obj.barArea,1) < nRows
        obj.barArea(nRows,1) = 0;
    end
    if size(obj.barAxialRigidity,1) < nRows
        obj.barAxialRigidity(nRows,1) = 0;
    end
    if size(obj.barLength,1) < nRows
        obj.barLength(nRows,1) = 0;
    end
end
