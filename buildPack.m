% buildPack Generates rotated 3D cell coordinates and collisionCylinder objects.
% function [x_locations, y_locations, z_top, z_bottom, batteryCells, patchHandles] = buildPack(diameter, height, row_length, column_length, pack_origin, pack_end, spacing, ax)
% Inputs (all distances in meters):
%   diameter      - Battery cell diameter (e.g., 0.018 for 18650)
%   height        - Battery cell height (e.g., 0.065 for 18650)
%   row_length    - Number of cells along the pack_origin -> pack_end direction
%   column_length - Number of cells perpendicular to that direction (+90 deg in XY)
%   pack_origin   - [x, y, z] base corner of the first cell's bottom center
%   pack_end      - [x, y, z] point defining the pack's X-axis orientation in XY
%   spacing       - Edge-to-edge gap between adjacent cells (0 = touching)
%   ax            - (Optional) Axes handle from gca to plot cells; omit or pass [] to skip
%
% Outputs:
%   x_locations   - column_length x row_length matrix of cell X centers
%   y_locations   - column_length x row_length matrix of cell Y centers
%   z_top         - column_length x row_length matrix of cell top Z heights (grasp height)
%   z_bottom      - column_length x row_length matrix of cell bottom Z heights
%   batteryCells  - 1 x N cell array of collisionCylinder objects for checkCollision
%   patchHandles  - 1 x N array of graphics patch handles (empty if ax is omitted)

function [x_locations, y_locations, z_top, z_bottom, batteryCells, patchHandles] = buildPack(diameter, height, row_length, column_length, pack_origin, pack_end, spacing, ax)


% build rotation from origin to end

rotationVector = pack_end - pack_origin;
rotationAngle = atan2(rotationVector(2), rotationVector(1));
R = rotZ(rotationAngle);

% Build meshgrid

pitch = diameter + spacing;

if pitch < diameter
    warning('Pitch (%.4f m) is smaller than cell diameter (%.4f m). Cells will overlap.', spacing, diameter);
end

% if (pack_end(1) - pack_origin(1)) < ((column_length * pitch) % Add
% something here to figure out if the spacing is too large for the
% start/end vectors

x_local_vec = (0:row_length-1) * pitch; % battery x location without rotation
y_local_vec = (0:column_length-1) * pitch; % battery y location without rotation

% battery top
[xLocal_top, yLocal_top, zlocal_top] = meshgrid(x_local_vec, y_local_vec, height);

%battery bottom

[xLocal_bottom, yLocal_bottom, zlocal_bottom] = meshgrid(x_local_vec, y_local_vec, 0);

% rotate locations

rotated_coords_top = R * [xLocal_top(:)'; yLocal_top(:)'; zlocal_top(:)'];
rotated_coords_bottom = R * [xLocal_bottom(:)'; yLocal_bottom(:)'; zlocal_bottom(:)'];

size_locations = size(xLocal_top);

x_locations = reshape(pack_origin(1) + rotated_coords_top(1, :), size_locations);
y_locations = reshape(pack_origin(2) + rotated_coords_top(2, :), size_locations);

z_bottom = reshape(pack_origin(3) + rotated_coords_bottom(3, :), size_locations);
z_top = reshape(pack_origin(3)+height + rotated_coords_top(3, :), size_locations);

% 4. Create collisionCylinder objects centered at each cell's midpoint
    z_mid    = (z_top + z_bottom) / 2;
    numCells = numel(x_locations);
    batteryCells = cell(1, numCells);

    plotCells = (nargin >= 8 && ~isempty(ax));
    if plotCells
        patchHandles = gobjects(1, numCells);
        hold(ax, 'on');
    else
        patchHandles = gobjects(0);
    end

    for i = 1:numCells
        cellObj = collisionCylinder(diameter / 2, height);
        cellObj.Pose = trvec2tform([x_locations(i), y_locations(i), z_mid(i)]);
        batteryCells{i} = cellObj;

        if plotCells
            [~, pObj] = show(cellObj, 'Parent', ax);
            pObj.FaceColor = [0.2, 0.5, 0.8];
            pObj.EdgeColor = 'none';
            patchHandles(i) = pObj;
        end
    end

    if plotCells
        hold(ax, 'off');
    end

end