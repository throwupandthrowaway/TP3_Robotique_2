% L3 Elec/Méca – LU3MEE01
% TP3

clear all
clc

% Paramètres de la communications série
PORT = 9;   % A modifier avec le n° du port COM utilisé
offset=512
ID=[40,31,84];
%%
%Q2 Remise a 0
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)
%%
%Q3
THf = mod_geo_dir(modele)
angle=pi/2
R=rotation_Z_etu(angle)

a=inv_rotation_Z_etu(R)
%A Sans les limites

for test = 1:3 %Boucle de positions aléatoires

position=[pi,0,0] + randn(3,1)
modele.setAngularPosition(position)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
waitforbuttonpress 

end
%%
% Remise a 0
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)


%B Avec les limites
position=[pi,pi/4,3/pi];


pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
for k=1:3   %Mise en place d'une nouvelle position aux valeurs angulaires limites
val_min=val_min_ID(k);
val_max=val_max_ID(k);

pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
new_pos(k)=step2angle(pos_check(k),offset); 
end

modele.setAngularPosition(new_pos)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180

for m=1:3
    pos=pos_check(m);
    maquette.setSpeed(ID(m),100);
    maquette.setStepPosition(ID(m),pos);
end



%%
% Remise a 0
%B Avec les limites
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)

position=[pi,pi,pi];
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);

    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
end

modele.setAngularPosition(new_pos)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180

for k=1:3
    pos=pos_check(k);
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end


%%
% Remise a 0
%B Avec les limites
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)

position=[pi/2,pi/2,pi/2];
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);

    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
end

modele.setAngularPosition(new_pos)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180

for k=1:3
    pos=pos_check(k);
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end


waitforbuttonpress
%%
%Q4 En ce qui concerne la trajectoire du robot dans l'espace opérationnel,
%nous ne pouvons pas la controler. Mais le robot fait en sorte d'avoir le
%déplacement le plus efficace possible, en prenant en compte les angles
%limites.

%%
%Q5 et Q6

position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    

target=[-0.5,-0.5,pi/2]
 %Arrivée de l'extrémité du bras vers une position donnée

[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(3))

n=50

while n>1

position=[q1(1)/n,q1(2)/n,q1(3)/n]%angles
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),100);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
n=n-1
end

%%
%Génération de trajectoires

% définir une position de depart et une position d'arrivée
%  (x,y,theta)
% définir le nombre de points n = 30 par exemple
% discrétisation de la trajectoire  
% calcul des valeurs des articulations q avec mod_geo_inv
% mod_geo_inv va nous donner deux solutions q1 et q2
%      donc faut choisir une seule solution
% utiliser step2angle pour convertir le pas en angle

%%
position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end  

T=modele.mod_geo_dir();
xi=(T(1:1),T(1:2),inv_rotation_Z_etu(THf(1:3,1:3))/pi*180);
%%

clc
position=[0,0,0]%angles

modele.setAngularPosition(position);
modele.plot(0,'red',0);
modele=robot('model', [0.93,0.93,0.9]);
maquette = robot('real',PORT,1000000);
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    

target=[1,0,0];
 %Arrivée de l'extrémité du bras vers une position donnée

[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(3));

n=50;
deltap= ([q1(1),q1(2),q1(3)]-[0,0,0])/n %en angles
%[0.93+0.93+0.9 en X,0 en Y,0 en THETA] est la position initiale du robot
%deltap nous donne des dtheta pour chaque bras
while n>1

    position_step=zeros(1,length(position));
    
    pos_check=zeros(1,length(position));
    new_pos=zeros(1,length(position));
    
    val_min_ID=[190,144,144];%en step
    val_max_ID=[834,880,880];%en step
    
        for k=1:3
            val_min=val_min_ID(k);%step
            val_max=val_max_ID(k);%step 
            
            position_step(k)=maquette.getStepPosition(ID(k));
            %On obtient les positions de chaque moteurs en pas
            
            next_step=position_step(k)+angle2step(deltap(k),offset);
            %Le prochain pas pour chaque bras
            
            pos_check(k) = limit(next_step,val_min,val_max);
            %on vérifie si ce pas est possible
            
            new_pos(k)=step2angle(pos_check(k),offset); 
            %donne des angles pour le dessin
            modele.setAngularPosition(new_pos);
            modele.plot(0,'blue',1);

        end
%     for k=1:3
%         pos=pos_check(k);
%         maquette.setSpeed(ID(k),100);
%         maquette.setStepPosition(ID(k),pos);
%     end
%     

THf = mod_geo_dir(modele);

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180;
drawnow %Tracé du déplacement de l'extrémité
n=n-1
end

