function [feedback,s] = trackingFeedback(e,p)
%TRACKINGFEEDBACK Linear and saturated feedback for a column of errors.
%#codegen
s = p.c.' * e;
feedback = p.k.' * e + p.h * satfun(s/p.b);
end
