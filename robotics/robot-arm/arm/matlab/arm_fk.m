function T = arm_fk(q)
% Forward kinematics from the DH table (standard convention), result in mm.
%        theta   d    a    alpha
dh = [ q(1)    95    0    pi/2
       q(2)     0  120    0
       q(3)     0  120    0
       q(4)     0  130    0 ];
T = eye(4);
for k = 1:4
    ct = cos(dh(k,1)); st = sin(dh(k,1)); ca = cos(dh(k,4)); sa = sin(dh(k,4)); a = dh(k,3);
    T = T * [ct -st*ca st*sa a*ct; st ct*ca -ct*sa a*st; 0 sa ca dh(k,2); 0 0 0 1];
end
end
