function [t,y,ssR] = lqnODE(X0,MU,NT,NC)
import Gillespie.*

% Make sure vector components are doubles
X0 = double(X0);
MU = double(MU);

% Make sure all vectors are row vectors
if(iscolumn(X0))
    X0 = X0';
end
if(iscolumn(MU))
    MU = MU';
end
if(iscolumn(NT))
    NT = NT';
end
if(iscolumn(NT))
    NC = NC';
end

p.MU = MU;
p.NT = NT;
p.NC = NC;
p.delta = 10^2; % context switch rate (reduced for ODE stiffness)

%probchoices - actual probabilities from framework model
p.P_Task1_acquire=1.0;
p.P_Task2_acquire=1.0;
p.P_acti0_to_acti01=1.0;
p.P_acti1_to_acti12=1.0;
p.P_sync_complete=1.0;
p.P_work_complete=1.0;


%states name
%X(1)=XTask0_think;
%X(2)=XEntr0→Entr1;
%X(3)=XEntr1_a;
%X(4)=XEntr1_acti1;
%X(5)=XEntr1→Entr2;
%X(6)=XEntr1_g;
%X(7)=XEntr2_a;
%X(8)=XEntr2_acti2;
%X(9)=XEntr2_g;


%task ordering
%1=Task0;
%2=Task1;
%3=Task2;


% Jump matrix
jump=[-1,  +1,  +1,  +0,  +0,  +0,  +0,  +0,  +0;  % Task0_thinking -> Entr0 calls Entr1 + Entr1_acquire
               +0,  +0,  -1,  +1,  +0,  +0,  +0,  +0,  +0;  % Entr1_acquire -> Entr1_acti1
               +0,  +0,  +0,  -1,  +1,  +0,  +1,  +0,  +0;  % Entr1_acti1 -> Entr1 calls Entr2 + Entr2_acquire
               +0,  +0,  +0,  +0,  +0,  +0,  -1,  +1,  +0;  % Entr2_acquire -> Entr2_acti2
               +1,  -1,  +0,  +0,  +0,  -1,  +0,  +0,  +0;  % Entr1_ghost + Entr0 calls Entr1 -> Task0_thinking
               +0,  +0,  +0,  +0,  -1,  +1,  +0,  +0,  -1;  % Entr2_ghost + Entr1 calls Entr2 -> Entr1_ghost
               +0,  +0,  +0,  +0,  +0,  +0,  +0,  -1,  +1;  % Entr2_acti2 -> Entr2_ghost
               ];

T = @(X)propensities_2state(X,p);
opts = odeset('Events',@(t,y)eventfun(t,y,jump,T));
[t,y]=ode15s(@(t,y) jump'*T(y),linspace(0,1000,10001), X0,opts);

ssR=T(y(end,:)');

end

% Propensity rate vector (CTMC)
function Rate = propensities_2state(X, p)
    Rate = [p.P_acti0_to_acti01*p.MU(1)*X(1);
    		p.P_Task1_acquire*p.delta*min(X(3),p.NT(2)-(X(4)+X(5)));
    		p.P_acti1_to_acti12*p.MU(4)*min(X(4),p.NC(2));
    		p.P_Task2_acquire*p.delta*min(X(7),p.NT(3)-(X(8)));
    		p.P_sync_complete*p.delta*min(X(6),X(2));
    		p.P_sync_complete*p.delta*min(X(9),X(5));
    		p.P_work_complete*p.MU(8)*min(X(8),p.NC(3));
    		];
    Rate(isnan(Rate))=0;
end

function [x,isterm,dir] = eventfun(t,y,jump,T)
dy = jump'*T(y);
%x = norm(dy) - 1e-5;
x=max(abs(dy)) - 1e-8;
isterm = 1;
dir = 0;
end