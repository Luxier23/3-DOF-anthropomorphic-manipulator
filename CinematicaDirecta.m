close all
clear all
clc
%%
a = arduino('COM3','Uno','Libraries','Servo')

s1 = servo(a,'D3');
s2 = servo(a,'D5');
s3 = servo(a,'D6');
s4 = servo(a,'D9');

%% Cinematica Directa
close all

qi = [0 0 0]';

% Medidas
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

%Seleccion de valores finales
qf = [pi/4 pi/4 pi/4]';

%Calcular cinematica directa
T03 = T01(qf(1))*T12(qf(2))*T23(qf(3))

Dibujar_Manipulador({T01(qf(1)) T12(qf(2)) T23(qf(3))},{'RRR'},0.8);
view([0 30])

%Validacion de las posiciones articulares
if(qf(1)<-pi/2 | qf(1)>pi/2 | qf(2)<-pi/2 | qf(2)>pi/2 | qf(3)<-pi/2 | qf(3)>pi/2)
        disp("Posición alcanzable solo teoricamente")
    else
        disp("Posición alcanzable físicamente")
        %Planificacion de trayectorias
        s = 5;
        a = movimiento(qi,qf,s);
        tic
        while toc <= s
            q1 = a*[1 toc toc^2 toc^3]';
            q_arduino = (q1 + pi/2)/pi
            writePosition(s1,q_arduino(1))
            writePosition(s2,1-q_arduino(2))
            writePosition(s3,q_arduino(3))
        end
end

qi = qf;
%% FUNCIONES

function a = movimiento(qi,qf,tf)
        a =  [qi zeros(3,1) qf zeros(3,1)]*[1 0 0 0;
             0 1 0 0;
             -(3/tf^2) -(2/tf) (3/tf^2) -(1/tf);
             (2/tf^3) (1/tf^2) -(2/tf^3) (1/tf^2)]';
end