#include <iostream>
#include <vector>
#include <numeric> 
#include <cmath>
#include <fstream>
#include <sstream>
class value
{
    public:
        std::vector<double> x;
        std::vector<double> y;
        double m;
        double b;
        value(const std::vector<double>& x = {},const std::vector<double>& y = {},double m =0.0,double b =0.0){
            this->x=x;
            this->y=y;
            this->m=m;
            this->b=b;

        }
        double sum_x(){
            return std::accumulate(x.begin(), x.end(), 0.0f);
        }

        double sum_y(){
            return std::accumulate(y.begin(), y.end(), 0.0f);
        }

        double sum_xy()
        {
            std::vector<double> product_xy;
            for(int i =0;i<x.size();i++)
            {
              
                product_xy.push_back(x[i]*y[i]);
   
            }
            return std::accumulate(product_xy.begin(), product_xy.end(), 0.0f);


        }

        double x_squared(){
            std::vector<double> x_sq;

            for(int i =0;i<x.size();i++)
            {
                x_sq.push_back(std::pow(x[i], 2));
            }

            return std::accumulate(x_sq.begin(), x_sq.end(), 0.0f);
           
        }

        void calculate_regression()
        {
            int n = x.size();

            double x_sum=sum_x();
            double y_sum=sum_y();
            double xy_sum=sum_xy();
            double x_square=x_squared();
            m= ((n * xy_sum) - (x_sum * y_sum)) / ((n * x_square) - (x_sum * x_sum));;
            b=(y_sum - m*x_sum)/n;

        }
        std::vector<double> predict_values()
        {
            std::vector <double> new_y;
            for(int i =0;i<x.size();i++)
            {
                new_y.push_back((m*x[i] + (b)));
            }
            return new_y;
        }
        void display_predictions() {
            std::cout << "Predicted Values: \n";
            std::vector <double> predict_y = predict_values();
            for(int i =0;i<x.size();i++)
            {
                std::cout << "X: "<< "[" << x[i] << "]" << " Y: " << "[" << predict_y[i]  << "]" << "\n"; 
            }
            std::cout << std::endl;
        }
        




};



int main() {
    std::vector<double> x, y;

    std::string filename;
    std::cout << "Enter the file name you want to get the data from => ";
    std::getline(std::cin, filename);

    std::ifstream readFile(filename);
    if (readFile.fail()) {
        std::cout << "Error opening file ...." << std::endl;
        return 1;  
    } else {
        std::cout << "File opened successfully" << std::endl;
    }

    std::string line;
    int line_number = 0;

    while (std::getline(readFile, line)) {
        line_number++;
        std::stringstream ss;
        ss.str(line);
        std::string label; 
        double x_val, y_val, theta_val;

        ss >> label >> x_val >> label >> y_val >> label >> theta_val;

        if (ss.fail()) {
            std::cout << "Failed to parse line " << line_number << ": " << line << std::endl;
            continue;
        }

        x.push_back(x_val);
        y.push_back(y_val);

        
    }

    readFile.close();

    value reg(x, y);
    reg.calculate_regression();
    reg.display_predictions();

    return 0;
}