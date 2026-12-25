% Run after a simulation, using the variable out from Simulink.
figure('Name','Flight path','Color','w')
xyz = out.pos1(:,[5 6 1]);
plot3(xyz(:,1),xyz(:,2),xyz(:,3),'LineWidth',1.5)
hold on
if ismember('pos2',out.who)
    xyz = out.pos2(:,[5 6 1]);
    plot3(xyz(:,1),xyz(:,2),xyz(:,3),'--','LineWidth',1.5)
    legend('Single PID','Cascade PID','Location','best')
end
grid on
axis equal
xlabel('X (m)')
ylabel('Y (m)')
zlabel('Z (m)')
title('Flight path')
