clear;
clc;
close all;

% LOAD MODEL (31 FAULTS)
load fault_model31.mat
centroids = model(:,1:end-1);
if size(centroids,2) ~= 9
    error('fault_model31.mat must contain 9 features');
end

% SERIAL CONFIGURATION
s = serialport("COM7",57600);
configureTerminator(s,"LF");
flush(s);
fprintf('\n');
fprintf('====================================\n');
fprintf('Realtime Diagnosis Started\n');
fprintf('====================================\n');

% LOOP
while true
    N = 60;
    ia = zeros(N,1);
    ib = zeros(N,1);
    ic = zeros(N,1);

    % WAIT FOR START
    line = "";
    while ~contains(line,"START")
        line = strtrim(readline(s));
    end

    % RECEIVE FRAME
    k = 1;
    while k <= N
        line = strtrim(readline(s));
        if contains(line,"END")
            break;
        end
        x = sscanf(line,'%f,%f,%f');

        if numel(x) == 3
            ia(k) = x(1);
            ib(k) = x(2);
            ic(k) = x(3);
            k = k + 1;
        end
    end

    % REMOVE UNUSED SAMPLES
    ia = ia(1:k-1);
    ib = ib(1:k-1);
    ic = ic(1:k-1);

    % CHECK FRAME
    if length(ia) < 20
        fprintf('Frame Rejected\n');
        continue;
    end

    % MOVING AVERAGE FILTER
    ia = movmean(ia,5);
    ib = movmean(ib,5);
    ic = movmean(ic,5);

    % RMS FEATURES
    Ia_rms = rms(ia);
    Ib_rms = rms(ib);
    Ic_rms = rms(ic);

    % CLARKE TRANSFORM
    ialpha = (2/3)*(ia - 0.5*ib - 0.5*ic);
    ibeta = (2/3)*((sqrt(3)/2)*(ib-ic));

    % OUTLIER CHECK
    if abs(mean(ialpha)) > 5 || abs(mean(ibeta)) > 5
        fprintf('Invalid Frame\n');
        continue;
    end

    % THETA
    theta = atan2(ibeta,ialpha);

    % FFT
    L = length(theta);
    Y = fft(theta);
    P2 = abs(Y)/L;
    P1 = P2(1:floor(L/2)+1);

    if length(P1) > 2
        P1(2:end-1) = 2*P1(2:end-1);
    end

    % HARMONICS
    H1 = 0;
    H2 = 0;
    H3 = 0;
    H4 = 0;

    if length(P1) >= 2
        H1 = P1(2);
    end

    if length(P1) >= 3
        H2 = P1(3);
    end

    if length(P1) >= 4
        H3 = P1(4);
    end

    if length(P1) >= 5
        H4 = P1(5);
    end

    % FEATURE VECTOR (9 FEATURES)
    feature = [mean(ialpha), mean(ibeta), H1, H2, H3, H4, Ia_rms, Ib_rms,Ic_rms];

    % DISTANCE TO CENTROIDS
    d = vecnorm( centroids - feature, 2, 2);
    [mindist,idxMin] = min(d);

    % FAULT ID
    faultID = model(idxMin,end);

    % FAULT NAME
    switch faultID
        case 0
            faultName = 'Healthy';
        case 1
            faultName = 'Sa1';
        case 2
            faultName = 'Sa2';
        case 3
            faultName = 'Sa3';
        case 4
            faultName = 'Sa4';
        case 5
            faultName = 'Sa1-Sa2';
        case 6
            faultName = 'Sa3-Sa4';
        case 7
            faultName = 'Sa1-Sa4';
        case 8
            faultName = 'Sa2-Sa3';
        case 9
            faultName = 'Sa1-Sb1';
        case 10
            faultName = 'Sa4-Sb4';
        case 11
            faultName = 'Sb1';
        case 12
            faultName = 'Sb2';
        case 13
            faultName = 'Sb3';
        case 14
            faultName = 'Sb4';
        case 15
            faultName = 'Sb1-Sb2';
        case 16
            faultName = 'Sb3-Sb4';
        case 17
            faultName = 'Sb1-Sb4';
        case 18
            faultName = 'Sb2-Sb3';
        case 19
            faultName = 'Sb1-Sc1';
        case 20
            faultName = 'Sb4-Sc4';
        case 21
            faultName = 'Sc1';
        case 22
            faultName = 'Sc2';
        case 23
            faultName = 'Sc3';
        case 24
            faultName = 'Sc4';
        case 25
            faultName = 'Sc1-Sc2';
        case 26
            faultName = 'Sc3-Sc4';
        case 27
            faultName = 'Sc1-Sc4';
        case 28
            faultName = 'Sc2-Sc3';
        case 29
            faultName = 'Sc1-Sa1';
        case 30
            faultName = 'Sc4-Sa4';
        otherwise
            faultName = 'Unknown';
    end

    % DISPLAY RESULT
    fprintf('\n');
    fprintf('====================================\n');

    fprintf('Feature Vector:\n');
    disp(feature);

    fprintf('Ia_rms = %.4f\n',Ia_rms);
    fprintf('Ib_rms = %.4f\n',Ib_rms);
    fprintf('Ic_rms = %.4f\n',Ic_rms);

    fprintf('Nearest Distance = %.6f\n',mindist);

    fprintf('Fault ID   = %d\n',faultID);

    fprintf('Fault Name = %s\n',faultName);

    % SEND TO STM32
    writeline(s,faultName);

end

% CLEANUP
clear s;