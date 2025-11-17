close all
clear all
clc

a = arduino('COM3','Uno','Libraries','Servo')

s1 = servo(a,'D3');
s2 = servo(a,'D5');
s3 = servo(a,'D6');
s4 = servo(a,'D9');

%%
bot = Bot_youBot();

%% Establecer Posicion Inicial
cla

q = [-pi/8 -pi/4 pi/4];

if(q(1)<-pi/2 | q(1)>pi/2 | q(2)<-pi/2 | q(2)>pi/2 | q(3)<-pi/2 | q(3)>pi/2)
        disp("Posición alcanzable solo teoricamente")
    else
        disp("Posición alcanzable físicamente")
        q_arduino = (q + pi/2)/pi;
        writePosition(s1,q_arduino(1));
        writePosition(s2,1-q_arduino(2));
        writePosition(s3,q_arduino(3));
end

%% Cinematica diferencial inversa - Seguimiento de trayectorias
%Medidas
a1 = 0.6;
a2 = 6.4;
a3 = 12.5;
d1 = 3.5;

T01 = @(theta1) [cos(theta1+pi/2) 0 sin(theta1+pi/2) a1*cos(theta1+pi/2);...
               sin(theta1+pi/2) 0 -cos(theta1+pi/2) a1*sin(theta1+pi/2);...
               0           1 0            d1;...
               0 0 0 1];
T12 = @(theta2) [cos(theta2+pi/2) -sin(theta2+pi/2) 0 a2*cos(theta2+pi/2);...
               sin(theta2+pi/2) cos(theta2+pi/2)  0 a2*sin(theta2+pi/2);...
               0           0            1 0;...
               0 0 0 1];
T23 = @(theta3) [cos(theta3-pi/2) -sin(theta3-pi/2) 0 a3*cos(theta3-pi/2);...
               sin(theta3-pi/2) cos(theta3-pi/2)  0 a3*sin(theta3-pi/2);...
               0           0            1 0;...
               0 0 0 1];

%Posición objetivo y verificacion 
% tx = 7
% ty = 13
% tz = 5
Td = bot.ReferenceFrame_Pose();
xd = Td(1:3,4)*10;
tx = xd(1)
ty = xd(2)
tz = xd(3)

theta1 = atan2(ty,tx) - pi/2;
if (sqrt((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2 + (tz-d1)^2) > (a2+a3))
    disp("Posicion no alcanzable")
else
    disp("Posicion alcanzable") %Ejecucion del algoritmo
    T03 = T01(q(1))*T12(q(2))*T23(q(3));  
    K = diag ([1, 1, 1]);
    dt = 0.05;
    S = 30;
    
    %xd = [tx ty tz]';
    Td = bot.ReferenceFrame_Pose();
    xd = Td(1:3,4)*10;
    xi = T03(1:3, 4);
    
    % q_plot = [];
    % qp_plot = [];
    % xi_plot = [];
    % xf_plot = [];
    % t_plot = [];
    
    for t=dt:dt:S
    
        T1 = T01(q(1));
        T02 = T1 * T12(q(2));
        T03 = T02 * T23(q(3));
    
        Z0 = [0 0 1]';
        t0 = [0 0 0]';
        
        t1 =  T1 (1:3, 4);     Z1 =  T1 (1:3, 3);
        t2 = T02 (1:3, 4);     Z2 = T02 (1:3, 3);
        t3 = T03 (1:3, 4);      
        
        Jv = [cross(Z0, t3-t0) cross(Z1, t3-t1) cross(Z2, t3-t2)];
    
        xi = T03 (1:3, 4);
        %xd = [tx ty tz]';
        Td = bot.ReferenceFrame_Pose();
        xd = Td(1:3,4)*10;
    
        Ji = inv(Jv);
    
        qp = Ji*(K*(xd - xi));
    
        q = q + (qp*dt);
    
        q_arduino = (q + pi/2)/pi;
        writePosition(s1,q_arduino(1))
        writePosition(s2,1-q_arduino(2))
        writePosition(s3,q_arduino(3))
    
        % q_plot = [q_plot q];
        % qp_plot = [qp_plot qp];
        % xi_plot = [xi_plot xi];
        % xf_plot = [xf_plot xd];
        % t_plot = [t_plot t];
        % 
    
    end
end

% figure
% hold on
% grid on
% title ('Posición articular vs Tiempo')
% plot(t_plot, q_plot');
% legend('\theta 1','\theta 2','\theta 3')
% xlabel('Segundos');
% ylabel('rad');
% 
% figure
% hold on
% grid on
% title ('Velocidad articular vs Tiempo')
% plot(t_plot, qp_plot');
% legend('\theta 1','\theta 2','\theta 3')
% xlabel('Segundos');
% ylabel('rad/seg');
% 
% figure
% hold on
% grid on
% title ('Posición deseada y posición actual')
% plot(t_plot, xi_plot);
% plot(t_plot, xf_plot);
% legend('xi','yi','zi', 'xf','yf','zf')
% xlabel('Tiempo');
% ylabel('Posicion actual');
