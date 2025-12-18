%% ========================================================================
%  Buck DC-DC Converter with Sliding Mode Control (SMC)
%  Switching Model + Full Loss and Efficiency Analysis
%
%  Industrial / Research Grade MATLAB Implementation
%
%  Author: ---
%  Repository: Buck-SMC-Efficiency-Analysis
%
%  Description:
%  High-fidelity switching model of a buck DC–DC converter controlled by
%  digital Sliding Mode Control (SMC), including detailed conduction and
%  switching loss modeling and comprehensive efficiency analysis.
% ========================================================================

clear; clc; close all;

%% ========================================================================
% 1. SYSTEM PARAMETERS
% ========================================================================

% ---------------- Electrical Specifications ----------------
Vin   = 24;            % Input voltage [V]
Vref  = 12;            % Desired output voltage [V]
Rload = 10;            % Load resistance [Ohm]

% ---------------- Passive Components ------------------------
L  = 150e-6;           % Inductance [H]
C  = 220e-6;           % Capacitance [F]
RL = 0.08;             % Inductor ESR [Ohm]

% ---------------- Semiconductor Parameters ------------------
Rds = 0.04;            % MOSFET Rds(on) [Ohm]
Vd  = 0.7;             % Diode forward voltage [V]

tr = 40e-9;            % MOSFET rise time [s]
tf = 40e-9;            % MOSFET fall time [s]

% ---------------- Control Parameters ------------------------
lambda = 800;          % Sliding surface coefficient

% ---------------- Switching & Simulation --------------------
fsw  = 50e3;           % Switching frequency [Hz]
Ts   = 1/fsw;          % Switching period [s]

Tsim = 0.03;           % Total simulation time [s]
dt   = Ts/40;          % Integration step [s]

t = 0:dt:Tsim;
N = length(t);

%% ========================================================================
% 2. STATE VARIABLES INITIALIZATION
% ========================================================================

iL = zeros(1,N);       % Inductor current [A]
Vo = zeros(1,N);       % Output voltage [V]
S  = zeros(1,N);       % Switching signal (0 or 1)

int_error = 0;         % Integral of voltage error

%% ========================================================================
% 3. MAIN SIMULATION LOOP (SWITCHING MODEL + SMC)
% ========================================================================

for k = 2:N

    % -------- Voltage Error --------
    error = Vref - Vo(k-1);
    int_error = int_error + error*dt;

    % -------- Sliding Surface --------
    s = error + lambda*int_error;

    % -------- Switching Logic --------
    if s > 0
        S(k) = 1;
    else
        S(k) = 0;
    end

    % -------- Buck Converter Dynamics --------
    diL = (1/L) * ( S(k)*Vin - Vo(k-1) - iL(k-1)*RL );
    dVo = (1/C) * ( iL(k-1) - Vo(k-1)/Rload );

    % -------- Numerical Integration (Euler) --------
    iL(k) = iL(k-1) + diL*dt;
    Vo(k) = Vo(k-1) + dVo*dt;
end

%% ========================================================================
% 4. STEADY-STATE EXTRACTION
% ========================================================================

idx = round(0.8*N):N;   % Last 20% as steady-state window

Vo_ss = Vo(idx);
iL_ss = iL(idx);
S_ss  = S(idx);

%% ========================================================================
% 5. ELECTRICAL PERFORMANCE METRICS
% ========================================================================

Vout_avg    = mean(Vo_ss);
Vout_ripple = max(Vo_ss) - min(Vo_ss);

IL_avg = mean(iL_ss);
IL_rms = rms(iL_ss);

Iout_avg = Vout_avg / Rload;
D_avg    = mean(S_ss);

Pout = Vout_avg * Iout_avg;

%% ========================================================================
% 6. LOSS MODELING AND EFFICIENCY ANALYSIS
% ========================================================================

% -------- Conduction Losses --------
P_L   = IL_rms^2 * RL;                 % Inductor copper loss
P_MOS = D_avg * IL_rms^2 * Rds;        % MOSFET conduction loss
P_D   = (1 - D_avg) * Iout_avg * Vd;   % Diode conduction loss

% -------- Switching Loss --------
P_sw = 0.5 * Vin * IL_avg * (tr + tf) * fsw;

% -------- Total Loss and Efficiency --------
P_loss_total = P_L + P_MOS + P_D + P_sw;
Efficiency   = Pout / (Pout + P_loss_total);

%% ========================================================================
% 7. PROFESSIONAL VISUALIZATION
% ========================================================================

figure('Color','w','Position',[100 100 1200 800])

subplot(3,2,1)
plot(t,Vo,'LineWidth',2)
yline(Vref,'--r','LineWidth',1.5)
grid on
xlabel('Time [s]')
ylabel('V_o [V]')
title('Output Voltage Regulation')

subplot(3,2,2)
plot(t,iL,'LineWidth',2)
grid on
xlabel('Time [s]')
ylabel('i_L [A]')
title('Inductor Current')

subplot(3,2,3)
stairs(t,S,'LineWidth',1.2)
grid on
xlabel('Time [s]')
ylabel('Switch State')
title('Switching Signal')

subplot(3,2,4)
bar([P_L P_MOS P_D P_sw])
set(gca,'XTickLabel',{'Inductor','MOSFET','Diode','Switching'})
ylabel('Power Loss [W]')
title('Loss Breakdown')
grid on

subplot(3,2,[5 6])
text(0.05,0.85,sprintf('Average Output Voltage     : %.4f V',Vout_avg),'FontSize',12)
text(0.05,0.75,sprintf('Output Voltage Ripple      : %.4f V',Vout_ripple),'FontSize',12)
text(0.05,0.65,sprintf('Inductor RMS Current       : %.4f A',IL_rms),'FontSize',12)
text(0.05,0.55,sprintf('Output Power               : %.4f W',Pout),'FontSize',12)
text(0.05,0.45,sprintf('Total Power Loss           : %.4f W',P_loss_total),'FontSize',12)
text(0.05,0.35,sprintf('Overall Efficiency         : %.2f %%',Efficiency*100),'FontSize',12)
axis off
title('Performance Summary Report')

%% ========================================================================
% 8. CONSOLE REPORT (NUMERICAL)
% ========================================================================

fprintf('\n========== BUCK CONVERTER PERFORMANCE REPORT ==========\n');
fprintf('Average Output Voltage      : %.4f V\n', Vout_avg);
fprintf('Output Voltage Ripple       : %.4f V\n', Vout_ripple);
fprintf('Inductor RMS Current        : %.4f A\n', IL_rms);
fprintf('Output Power                : %.4f W\n', Pout);
fprintf('Inductor Loss               : %.4f W\n', P_L);
fprintf('MOSFET Loss                 : %.4f W\n', P_MOS);
fprintf('Diode Loss                  : %.4f W\n', P_D);
fprintf('Switching Loss              : %.4f W\n', P_sw);
fprintf('Total Power Loss            : %.4f W\n', P_loss_total);
fprintf('Overall Efficiency          : %.2f %%\n', Efficiency*100);
fprintf('=======================================================\n');
