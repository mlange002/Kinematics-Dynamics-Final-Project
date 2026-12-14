robot.DataFormat = 'column';  robot.Gravity = [0 0 -9.81];
T = 1; % seconds per move
W = configSequence';
times = (0:size(W,2)-1)*T;
t = 0:0.01:times(end);
[q,qd,qdd] = quinticpolytraj(W, times, t);
qRef = timeseries(q',t); qdRef = timeseries(qd',t); qddRef = timeseries(qdd',t);
q0 = q(:,1);
out = sim('Control','StopTime',num2str(t(end)));

y = squeeze(out.simout.Data);  if size(y,1)==4, y = y'; end
e = y - interp1(t, q', out.simout.Time);
tau = zeros(4,numel(t));
for k = 1:numel(t)
    tau(:,k) = inverseDynamics(robot, q(:,k), qd(:,k), qdd(:,k));
end

figure; tiledlayout(3,1)
nexttile; plot(out.simout.Time,e); title('Tracking error'); legend('J1','J2','J3','J4')
nexttile; plot(t,qd);  title('Speed (rad/s; J3 m/s)')
nexttile; plot(t,tau); title('Torque (N m; J3 force in N)'); xlabel('Time (s)')
peakError = max(abs(e))
peakSpeed = max(abs(qd),[],2)'
peakTorque = max(abs(tau),[],2)'

tf = 0:0.2:t(end);
Y  = interp1(out.simout.Time, y, tf);
figure; ax = gca;
show(robot, Y(1,:)', 'PreservePlot', false, 'Parent', ax);
view(3); axis([-2 2 -2 2 0 1.6]); hold on
for k = 1:numel(tf)
    show(robot, Y(k,:)', 'PreservePlot', false, 'FastUpdate', true, 'Parent', ax);
    drawnow
end
hold off