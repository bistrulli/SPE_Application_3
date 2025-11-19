clear

%dimensione dipendi dal numero di nomi
X0=zeros(1,9);
MU=zeros(1,9);

state_names=["XTask0_{think}",...
"XEntr0→Entr1",...
"XEntr1_a",...
"XEntr1_{acti1}",...
"XEntr1→Entr2",...
"XEntr1_g",...
"XEntr2_a",...
"XEntr2_{acti2}",...
"XEntr2_g"
];

X0(1)=30;

% Set MU values for individual work activities (generalized philosophy)
MU(4)=1.0/0.1;
MU(8)=1.0/0.1;


% Set MU for reference task thinking state
MU(1)=1.0/1.0;


NT=[1 inf inf ];
NC=[1000 3 3 ];


names=["Entr0","Entr1","Entr2"];

[t,y,ssROde] = lqnODE(X0,MU,NT,NC);
[X,ssR] = lqn(X0,MU,NT,NC,100,1000,mean(diff(t(1:end-1))));

ssRm=mean(ssR,3);
Xm=mean(X,3);

% figure('Units', 'normalized', 'OuterPosition', [0 0 1 1]);
% hold on
% grid on
% box on
% plot(t,Xm',LineWidth=2.0);
% legend(state_names,'Orientation', 'vertical');
% fontsize(24,"pixels");

Tode=ssROde(1);
Tsim=ssRm(1,end);

RTode=X0(1)/Tode;
RTsim=X0(1)/Tsim;



% Calculate throughput for each entry
% Throughput = rate of acquire jump (universal for sync and async entries)
disp('=== ENTRY THROUGHPUT ===');
% Throughput for Entr1 - rate of thread acquisition (acquire -> work)
% Acquire state XEntr1_a is at index 3
% Looking for the jump that CONSUMES from acquire state (negative value at position 2)
throughput_Entr1 = 0;
%throughput_Entr1 = ssROde(2);
throughput_Entr1 = cumsum(ssRm(2,:))./linspace(0,size(ssRm,2),size(ssRm,2));
fprintf('Entry Entr1 throughput: %f\n', throughput_Entr1(end));
% Throughput for Entr2 - rate of thread acquisition (acquire -> work)
% Acquire state XEntr2_a is at index 7
% Looking for the jump that CONSUMES from acquire state (negative value at position 6)
throughput_Entr2 = 0;
throughput_Entr2 = cumsum(ssRm(4,:))./linspace(0,size(ssRm,2),size(ssRm,2));
fprintf('Entry Entr2 throughput: %f\n', throughput_Entr2(end));

% Calculate CPU utilization for each task
% CPU utilization = sum of steady-state queue lengths of all work activity states
disp('=== TASK CPU UTILIZATION ===');
% CPU utilization for Task1
cpu_util_Task1_raw = 0;
%cpu_util_Task1_raw = cpu_util_Task1_raw + y(end,4);
cpu_util_Task1_raw = cpu_util_Task1_raw + cumsum(Xm(4,:))./linspace(0,size(Xm,2),size(Xm,2));
% Limit CPU utilization by available cores (NC)
%cpu_util_Task1 = min(cpu_util_Task1_raw, NC(2));
cpu_util_Task1 = cumsum(min(Xm(4,:),NC(2)))./linspace(0,size(Xm,2),size(Xm,2));
fprintf('Task Task1 CPU utilization: %f (raw: %f, cores: %d)\n', cpu_util_Task1(end), cpu_util_Task1_raw(end), NC(2));
% CPU utilization for Task2
cpu_util_Task2_raw = cumsum(Xm(8,:))./linspace(0,size(Xm,2),size(Xm,2));
cpu_util_Task2_raw = cpu_util_Task2_raw + y(end,8);
% Limit CPU utilization by available cores (NC)
cpu_util_Task2 = cumsum(min(Xm(8,:),NC(3)))./linspace(0,size(Xm,2),size(Xm,2));
fprintf('Task Task2 CPU utilization: %f (raw: %f, cores: %d)\n', cpu_util_Task2(end), cpu_util_Task2_raw(end), NC(3));