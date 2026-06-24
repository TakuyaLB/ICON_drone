FROM ros:humble AS icon-stage-1

# copy all the source files over
# this is only used to install dependencies
# later we will use a mount bind instead
WORKDIR /icon
COPY ./ ./

# stuff that can be installed with rosdep
RUN apt update
RUN rosdep update
RUN rosdep install --from-paths src --ignore-src -y

# IPOPT
RUN git clone https://github.com/coin-or/Ipopt.git /ipopt
RUN mkdir -p /ipopt/build
WORKDIR /ipopt/build
RUN ../configure
RUN make
RUN make install

# CasADi
RUN git clone https://github.com/casadi/casadi.git -b main /casadi
RUN mkdir -p /casadi/build
WORKDIR /casadi/build
RUN cmake -DWITH_IPOPT=ON ..
RUN make
RUN make install

# cleanup
WORKDIR /
RUN rm -r ipopt casadi


# Docker uses so-called "layers" of files, which makes the image take up a lot of space
# here we are "flattening" those layers so that the disk usage is smaller
# we do this with by copying everything over: https://stackoverflow.com/a/22713551
FROM scratch
COPY --from=icon-stage-1 / /