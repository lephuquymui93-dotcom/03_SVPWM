clear;
clc;
close all;

% PARAMETERS
numClasses = 31;

% LOAD ALL DATASETS
Data = cell(numClasses,1);

for k = 0:numClasses-1
    filename = sprintf('dataset%d.mat',k);
    S = load(filename);
    Data{k+1} = S.dataset;
end

% FEATURE DIMENSION
numFeatures = size(Data{1},2);
fprintf('\n');
fprintf('====================================\n');
fprintf('Number of Features = %d\n',numFeatures);
fprintf('====================================\n');

% CLASS CENTERS
knownCenters = zeros(numClasses,numFeatures);
for k = 1:numClasses
    knownCenters(k,:) = mean(Data{k},1);
end

% FAULT CODES
faultCodes = (0:numClasses-1)';

% MERGE DATA
X = [];

for k = 1:numClasses
    X = [X; Data{k}];
end

% TRUE LABELS
labels_true = [];

for k = 0:numClasses-1
    labels_true = [labels_true; k*ones(size(Data{k+1},1),1)];
end

% K-MEANS
% INITIALIZED BY CLASS CENTERS
K = numClasses;
[idx,C] = kmeans( X,K,'Start',knownCenters,'MaxIter',5000,'Distance','sqeuclidean');

% ASSIGN LABEL TO EACH CENTROID
labels = zeros(K,1);

for i = 1:K
    d = vecnorm(knownCenters - C(i,:), 2, 2);
    [~,id] = min(d);
    labels(i) = faultCodes(id);
end

% CREATE MODEL
model = [C labels];

% DISPLAY MODEL
disp(' ');
disp('MODEL = ');
disp(model);

fprintf('\n');
for i = 1:K
    fprintf('Cluster %2d --> Fault %2d\n',i,model(i,end));
end
 
% FEATURE DESCRIPTION
if numFeatures == 9
    fprintf('\n');
    fprintf('Feature Vector:\n');
    fprintf('1  ialpha_mean\n');
    fprintf('2  ibeta_mean\n');
    fprintf('3  H1\n');
    fprintf('4  H2\n');
    fprintf('5  H3\n');
    fprintf('6  H4\n');
    fprintf('7  Ia_rms\n');
    fprintf('8  Ib_rms\n');
    fprintf('9  Ic_rms\n');

end

% SAVE MODEL
save('fault_model31.mat','model');
fprintf('\n');
fprintf('fault_model31.mat saved successfully\n');

% FIGURE 1
figure;

gscatter(X(:,1),X(:,2),idx);

hold on;
plot(C(:,1), C(:,2), 'kx', 'MarkerSize', 15, 'LineWidth', 3);
grid on;
xlabel('Feature 1');
ylabel('Feature 2');
title('K-Means Clusters (31 Classes)');

% FIGURE 2
figure;
subplot(1,2,1);

gscatter(X(:,1), X(:,2), labels_true);
grid on;
xlabel('Feature 1');
ylabel('Feature 2');
title('Before K-Means');
subplot(1,2,2);

gscatter(X(:,1),X(:,2), idx);
hold on;
plot(C(:,1), C(:,2),'kx', 'MarkerSize', 15, 'LineWidth', 3);
grid on;
xlabel('Feature 1');
ylabel('Feature 2');

title('After K-Means');

sgtitle('Comparison Before and After K-Means');

% TRAINING TEST
N = size(X,1);
predicted_labels = zeros(N,1);
for n = 1:N
    feature = X(n,:);
    d = vecnorm(model(:,1:end-1) - feature, 2, 2);
    [~,idxMin] = min(d);
    predicted_labels(n) = model(idxMin,end);
end

% ACCURACY
accuracy = 100 * mean( predicted_labels == labels_true);

fprintf('\n');
fprintf('====================================\n');
fprintf('Training Accuracy = %.2f %%\n',accuracy);
fprintf('====================================\n');

% CONFUSION MATRIX
figure;
confusionchart( labels_true, predicted_labels);

title(sprintf('Confusion Matrix (Accuracy = %.2f%%)',accuracy));

% PER-CLASS ACCURACY
Cmat = confusionmat(labels_true,predicted_labels);

classAcc = 100 * diag(Cmat) ./ sum(Cmat,2);

fprintf('\n');
fprintf('====================================\n');
fprintf('CLASSIFICATION ACCURACY\n');
fprintf('====================================\n');

for k = 0:numClasses-1
    fprintf('Fault %2d : %6.2f %%\n',k, classAcc(k+1));
end