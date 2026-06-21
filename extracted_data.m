clear;
clc;
close all;

% SERIAL CONFIGURATION
s = serialport("COM7",57600);
configureTerminator(s,"LF");
flush(s);

% PARAMETERS
N = 60;
Ndataset = 50;
dataset = zeros(Ndataset,9);

fprintf('\n');
fprintf('=====================================\n');
fprintf('DATA ACQUISITION STARTED\n');
fprintf('=====================================\n');

count = 0;

% ACQUIRE DATASET
while count < Ndataset

    fprintf('\n');
    fprintf('Waiting Frame %d / %d\n', ...
        count+1,Ndataset);

    ia = zeros(N,1);
    ib = zeros(N,1);
    ic = zeros(N,1);

    % WAIT FOR START
    line = "";
    while ~contains(line,"START")
        line = strtrim(readline(s));
    end

    % RECEIVE DATA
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

    fprintf('Received %d samples\n',k-1);

    % CHECK SAMPLE NUMBER
    if (k-1) ~= N
        fprintf('Incomplete frame -> Skip\n');
        continue;
    end

    % REMOVE UNUSED SAMPLES
    ia = ia(1:k-1);
    ib = ib(1:k-1);
    ic = ic(1:k-1);

    % MOVING AVERAGE
    ia = movmean(ia,3);
    ib = movmean(ib,3);
    ic = movmean(ic,3);

    % RMS 3 PHASE CURRENTS
    Ia_rms = rms(ia);
    Ib_rms = rms(ib);
    Ic_rms = rms(ic);

    % CLARKE TRANSFORM
    ialpha = (2/3) * (ia - 0.5*ib - 0.5*ic);
    ibeta = (2/3) * ((sqrt(3)/2) * (ib - ic));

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

    % FEATURE VECTOR
    feature = [mean(ialpha), mean(ibeta), H1, H2, H3, H4, Ia_rms, Ib_rms, Ic_rms ];

    % FEATURE CHECK
    if abs(feature(1)) > 1 || abs(feature(2)) > 1
        fprintf('Rejected Frame\n');
        fprintf('mean(ialpha)=%.4f\n', feature(1));
        fprintf('mean(ibeta)=%.4f\n',  feature(2));
        continue;
    end

    % STORE FEATURE
    count = count + 1;
    dataset(count,:) = feature;
    fprintf('Stored Feature %d\n',count);

    fprintf('Ia_rms = %.4f\n',Ia_rms);
    fprintf('Ib_rms = %.4f\n',Ib_rms);
    fprintf('Ic_rms = %.4f\n',Ic_rms);
    disp(feature);
end

% DISPLAY DATASET
disp(' ');
disp('Dataset Size = ');
disp(size(dataset));
disp(' ');
disp('Dataset = ');
disp(dataset);

% SAVE DATASET
save('dataset0.mat','dataset');
fprintf('\n');
fprintf('Dataset saved successfully\n');

% CLEANUP
clear s;