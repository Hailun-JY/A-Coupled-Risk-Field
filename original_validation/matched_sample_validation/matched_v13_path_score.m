function [risk,k] = matched_v13_path_score(A,w)
% 与 bounded_risk_field_v4 的部分场相同，取恒速路径上的最大值。
[L,k]=max(w(1)*A(:,:,1)+w(2)*A(:,:,2)+w(3)*A(:,:,3),[],2);
risk=-expm1(-L);
end
