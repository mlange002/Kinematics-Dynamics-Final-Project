robot.DataFormat = 'row';
rTool = 0.009;  d = 0;
rCell = cellDiam/2;  h = cellHeight;
C = [x_locations y_locations];  M = [x_mod y_mod];
hits = zeros(0,4); 

for k = 1:size(configSequence,1)-1
    i = ceil(k/6);  move = mod(k-1,6)+1;
    pts = [C(i+1:end,:); M(1:i-1+(move==6),:)];
    carrying = move >= 2 && move <= 4;
    shaft = false;  carried = false;
    for s = linspace(0,1,100)
        q = (1-s)*configSequence(k,:) + s*configSequence(k+1,:);
        X = getTransform(robot,q,endEffector);  p = X(1:3,4)';
        dist = hypot(pts(:,1)-p(1), pts(:,2)-p(2));
        shaft = shaft || (p(3) < h-1e-6 && any(dist < rTool+rCell-1e-6));
        carried = carried || (carrying && p(3)+d-h < h-1e-6 && any(dist < 2*rCell-1e-6));
    end
    if shaft || carried, hits(end+1,:) = [i move shaft carried]; 
    end
end
fprintf('%d moves with collisions\n', size(hits,1));
disp(hits(1:min(10,end),:))