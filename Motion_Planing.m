close all
clear all
clc

a = arduino('COM3','Uno','Libraries','Servo')

s1 = servo(a,'D3');
s2 = servo(a,'D5');
s3 = servo(a,'D6');
s4 = servo(a,'D9');

%% Establecer Posicion Inicial
cla

q = [pi/4 -pi/4 pi/4];

if(q(1)<-pi/2 | q(1)>pi/2 | q(2)<-pi/2 | q(2)>pi/2 | q(3)<-pi/2 | q(3)>pi/2)
        disp("Posición alcanzable solo teoricamente")
    else
        disp("Posición alcanzable físicamente")
        q_arduino = (q + pi/2)/pi;
        writePosition(s1,q_arduino(1));
        writePosition(s2,1-q_arduino(2));
        writePosition(s3,q_arduino(3));
end

%% Cinematica diferencial inversa - Planificación de trayectorias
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
tx = 2.7757
ty = -2.7757
tz = 20.5255

theta1 = atan2(ty,tx) - pi/2;
if (sqrt((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2 + (tz-d1)^2) > (a2+a3))
    disp("Posicion no alcanzable")
else
    disp("Posicion alcanzable") %Ejecucion del algoritmo
    T03 = T01(q(1))*T12(q(2))*T23(q(3));                                                      
    K = diag ([1, 1, 1]);
    dt = 0.05;
    S = 7;
    xf = [tx ty tz]';
    xi = T03 (1:3, 4);
    
    % q_plot = [];
    % qp_plot = [];
    % xi_plot = [];
    % xf_plot = [];
    % t_plot = [];
    
    Trans = [1 0 -3/(S^2)  2/(S^3);...
             0 1 -2/S      1/(S^2);...
             0 0  3/(S^2) -2/(S^3);...
             0 0  -1/S     1/(S^2)];
    A = [xi zeros(3,1) xf zeros(3,1)]*Trans;
    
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
    
        Ji = inv(Jv);
        
        xdxpd = A*[1 0; t 1; t^2 2*t; t^3 3*t^2];
        xd  = xdxpd(:, 1);
        xpd = xdxpd(:, 2);
    
        qp = Ji*(xpd + (K*(xd - xi)));
    
        q = q + (qp*dt);
    
        q_arduino = (q + pi/2)/pi;
        writePosition(s1,q_arduino(1))
        writePosition(s2,1-q_arduino(2))
        writePosition(s3,q_arduino(3))
    
        % q_plot = [q_plot q];
        % qp_plot = [qp_plot qp];
        % xi_plot = [xi_plot xi];
        % xf_plot = [xf_plot xf];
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
