close all
clear all
clc
%%
a = arduino('COM3','Uno','Libraries','Servo')

s1 = servo(a,'D3');
s2 = servo(a,'D5');
s3 = servo(a,'D6');
s4 = servo(a,'D9');

%% Establecer Posicion Inicial al manipulador y valores finales
qi = [0 -pi/4 pi/4]';
%qi = qf;
if(qi(1)<-pi/2 | qi(1)>pi/2 | qi(2)<-pi/2 | qi(2)>pi/2 | qi(3)<-pi/2 | qi(3)>pi/2)
        disp("Posición inicial alcanzable solo teoricamente")
    else
        disp("Posición inicial alcanzable físicamente")
        q_arduino = (qi + pi/2)/pi;
        writePosition(s1,q_arduino(1));
        writePosition(s2,1-q_arduino(2));
        writePosition(s3,q_arduino(3));
end

% Medidas
a1 = 0.6;
a2 = 6.4;
a3 = 12.5;
d1 = 3.5;

%Objetivo
tx = 8;
ty = 8;
tz = 10;

%% Cinematica Inversa
close all

% Calcular las articulaciones restantes en caso de ser valido
theta1 = atan2(ty,tx) - pi/2;
theta3 = acos(((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2 + (tz-d1)^2 - a2^2 - a3^2)/(2*a2*a3)) + pi/2;
theta2 = atan2(tz-d1,sqrt((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2)) - asin((a3*sin(theta3-pi/2))/sqrt((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2 + (tz - d1)^2)) - pi/2;
    


% Validar si es una posicion alcanzable con la ayuda de theta1
if (sqrt((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2 + (tz-d1)^2) > (a2+a3))
%if ((sqrt((tx - a1*cos(theta1+pi/2))^2 + (ty - a1*sin(theta1+pi/2))^2 + (tz-d1)^2) > (a2+a3)) | (T03(1:3,4) ~= [tx ty tz]'))  
    disp("Posicion no alcanzable")
else
    
    qf = [theta1 theta2 theta3]'

    T01 =         [cos(theta1+pi/2) 0 sin(theta1+pi/2) a1*cos(theta1+pi/2);...
               sin(theta1+pi/2) 0 -cos(theta1+pi/2) a1*sin(theta1+pi/2);...
               0           1 0            d1;...
               0 0 0 1];
    T12 =         [cos(theta2+pi/2) -sin(theta2+pi/2) 0 a2*cos(theta2+pi/2);...
                   sin(theta2+pi/2) cos(theta2+pi/2)  0 a2*sin(theta2+pi/2);...
                   0           0            1 0;...
                   0 0 0 1];
    T23 =         [cos(theta3-pi/2) -sin(theta3-pi/2) 0 a3*cos(theta3-pi/2);...
                   sin(theta3-pi/2) cos(theta3-pi/2)  0 a3*sin(theta3-pi/2);...
                   0           0            1 0;...
                   0 0 0 1];
    
    T03 = T01*T12*T23

    for i=1:3
        if abs(qf(i)) < 1e-4
            qf(i) = 0;
        end
    end
        
    Dibujar_Manipulador({T01 T12 T23},{'RRR'},0.8)
    view([0 30])

    if(theta1<-pi/2 | theta1>pi/2 | theta2<-pi/2 | theta2>pi/2 | theta3<-pi/2 | theta3>pi/2)
        disp("Posición alcanzable solo teoricamente")
    else
        disp("Posición alcanzable físicamente")
        
        

        % Planificacion de trayectorias
        s = 2;
        a = movimiento(qi,qf,s);
        tic
        while toc <= s
            q1 = a*[1 toc toc^2 toc^3]';
            q_arduino = (q1 + pi/2)/pi;
            writePosition(s1,q_arduino(1))
            writePosition(s2,1-q_arduino(2))
            writePosition(s3,q_arduino(3))
        end
    end
end


%% FUNCIONES UTILIZADAS

function a = movimiento(qi,qf,tf)
        a =  [qi zeros(3,1) qf zeros(3,1)]*[1 0 0 0;
             0 1 0 0;
             -(3/tf^2) -(2/tf) (3/tf^2) -(1/tf);
             (2/tf^3) (1/tf^2) -(2/tf^3) (1/tf^2)]';
end