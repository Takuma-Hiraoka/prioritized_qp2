#include <prioritized_qp_osqp/prioritized_qp_osqp.h>

namespace prioritized_qp_osqp{

  bool Task::isInitializeSolverRequired(Eigen::SparseMatrix<double,Eigen::ColMajor>& H,
                                        Eigen::SparseMatrix<double,Eigen::ColMajor>& A){
    return
      !this->solver_.isInitialized() ||
      this->solver_.workspace()->data->n != H.rows() ||
      this->solver_.workspace()->data->m != A.rows();
  }

  bool Task::initializeSolver(Eigen::SparseMatrix<double,Eigen::ColMajor>& H,
                              Eigen::VectorXd& gradient,
                              Eigen::SparseMatrix<double,Eigen::ColMajor>& A,
                              Eigen::VectorXd& lowerBound,
                              Eigen::VectorXd& upperBound){
    this->solver_.data()->clearHessianMatrix();
    this->solver_.data()->clearLinearConstraintsMatrix();
    this->solver_.clearSolver();

    this->solver_.data()->setNumberOfVariables(H.cols());
    this->solver_.data()->setNumberOfConstraints(A.rows());
    this->solver_.data()->setHessianMatrix(H);
    this->solver_.data()->setGradient(gradient);
    this->solver_.data()->setLinearConstraintsMatrix(A);
    this->solver_.data()->setLowerBound(lowerBound);
    this->solver_.data()->setUpperBound(upperBound);

    this->solver_.initSolver();
    return true;
  }

  bool Task::updateSolver(Eigen::SparseMatrix<double,Eigen::ColMajor>& H,
                          Eigen::VectorXd& gradient,
                          Eigen::SparseMatrix<double,Eigen::ColMajor>& A,
                          Eigen::VectorXd& lowerBound,
                          Eigen::VectorXd& upperBound){
    // OsqpEigenが保持するEigen配列のポインタを最新の配列に更新するため、毎回setし直す
    this->solver_.data()->clearHessianMatrix();
    this->solver_.data()->clearLinearConstraintsMatrix();
    this->solver_.data()->setHessianMatrix(H);
    this->solver_.data()->setGradient(gradient);
    this->solver_.data()->setLinearConstraintsMatrix(A);
    this->solver_.data()->setLowerBound(lowerBound);
    this->solver_.data()->setUpperBound(upperBound);

    this->solver_.updateHessianMatrix(Eigen::SparseMatrix<double,Eigen::ColMajor>(H));
    this->solver_.updateGradient(gradient);
    this->solver_.updateLinearConstraintsMatrix(Eigen::SparseMatrix<double,Eigen::ColMajor>(A));
    this->solver_.updateBounds(lowerBound,upperBound);

    return true;
  }

  bool Task::solve(bool forceColdStart){
    if(forceColdStart) this->solver_.clearSolverVariables();
    return this->solver_.solveProblem() == OsqpEigen::ErrorExitFlag::NoError;
  }

  Eigen::VectorXd Task::getSolution(){
    return this->solver_.getSolution();
  }
};
